"""
Closed-loop test of the compiled flight software against the rigid body simulator.

    setpoint -> sim_interface.dll (ESKF + controller) -> motor thrusts
                    ^                                         |
                    '-- IMU / mag / baro / GPS <- RigidBody <-'

Physics and IMU run at 1.6 kHz (the real IMU rate), the DLL is stepped at
400 Hz, magnetometer and barometer arrive at 50 Hz and GPS at 10 Hz.

Every constant comes from params.toml, read at startup: the same file the DLL is
compiled from. To test the controller against a plant it was not tuned for, set
[vehicle] keys under [sim.plant] there.

Usage:
    python -m simulator.simulate [--dll PATH] [--duration S] [--no-noise] [--no-plot]
                                 [--no-gps-update] [--no-mag-update] [--no-baro-update]
                                 [--no-flight-accel-update]
"""
from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from simulator.control_system_dll import DEFAULT_DLL_PATH, ControlSystemDLL
from simulator.frames import CoordinateSystem, Force, Torque, Vector
from simulator.params import load_params, params_hash, plant
from simulator.rigid_body import RigidBody
from simulator.solvers import RK4

# ---------------------------------------------------------------------------
# All constants: params.toml
# ---------------------------------------------------------------------------
PARAMS = load_params()
_PLANT = plant(PARAMS)
_SIM = PARAMS["sim"]

# Timing
IMU_PERIOD_US = PARAMS["timing"]["imu_period_us"]   # also the physics step
DT = IMU_PERIOD_US * 1e-6
CONTROL_EVERY = _SIM["timing"]["control_every"]
MAG_BARO_EVERY = _SIM["timing"]["mag_baro_every"]
GPS_EVERY = _SIM["timing"]["gps_every"]

# Environment
GRAVITY = PARAMS["physics"]["gravity_magnitude"]
MAG_FIELD_N = np.array(PARAMS["physics"]["mag_field_n"])   # ENU direction
ACCEL_GATE = PARAMS["eskf"]["accel_gate"]   # [m/s^2], accel update skipped outside g +/- this

# Simulated (true) airframe: [vehicle] with the [sim.plant] overrides
MASS = _PLANT["drone_mass"]
INERTIA = np.diag([_PLANT["drone_inertia_xx"], _PLANT["drone_inertia_yy"], _PLANT["drone_inertia_zz"]])
ARM_L1 = _PLANT["arm_l1"]                   # |y| of each motor, roll arm
ARM_L2 = _PLANT["arm_l2"]                   # |x| of each motor, pitch arm
DRAG_THRUST_RATIO = _PLANT["drag_thrust_ratio"]
FT_MAX = _PLANT["ft_max"]
ROTOR_DRAG = _SIM["aero"]["rotor_drag"]

# Motors 1..4 relative to the CoG (simulations/control_system/geometry.py,
# matches mixer.c), and spin about +z_b: +1 CCW, -1 CW.
MOTOR_POSITIONS = np.array([
    [+ARM_L2, -ARM_L1, 0.0],
    [-ARM_L2, -ARM_L1, 0.0],
    [-ARM_L2, +ARM_L1, 0.0],
    [+ARM_L2, +ARM_L1, 0.0],
])
SPIN_DIRECTIONS = np.array([1.0, -1.0, 1.0, -1.0])

OUTPUT_DIR = Path(__file__).resolve().parent / "output"

_BODY_ORIGIN = Vector(components=np.zeros(3), coordinate_system=CoordinateSystem.BODY)


_NOISE = _SIM["noise"]


@dataclass
class SensorNoise:
    """White noise per sample plus a constant gyro / accel bias. Defaults: [sim.noise]."""

    sigma_accel: float = _NOISE["accel_density"] / np.sqrt(DT)   # [m/s^2] per sample
    sigma_gyro: float = _NOISE["gyro_density"] / np.sqrt(DT)     # [rad/s] per sample
    gyro_bias: np.ndarray = field(default_factory=lambda: np.array(_NOISE["gyro_bias"]))
    accel_bias: np.ndarray = field(default_factory=lambda: np.array(_NOISE["accel_bias"]))
    sigma_gps: float = _NOISE["sigma_gps"]
    sigma_gps_vel: float = _NOISE["sigma_gps_vel"]
    sigma_baro: float = _NOISE["sigma_baro"]
    sigma_mag: float = _NOISE["sigma_mag"]

    @classmethod
    def ideal(cls) -> "SensorNoise":
        return cls(
            sigma_accel=0.0, sigma_gyro=0.0, gyro_bias=np.zeros(3), accel_bias=np.zeros(3),
            sigma_gps=0.0, sigma_gps_vel=0.0, sigma_baro=0.0, sigma_mag=0.0,
        )


@dataclass
class Updates:
    """Which ESKF measurement updates run. A disabled sensor is never pushed."""

    gps: bool = True
    mag: bool = True
    baro: bool = True
    flight_accel: bool = True


def setpoint(t: float) -> tuple[float, float, float, float]:
    """(altitude [m], roll, pitch, yaw [rad]): take off, attitude steps, descend."""
    if t < 1.0:
        return 0.0, 0.0, 0.0, 0.0
    if t < 8.0:
        return 2.0, 0.0, 0.0, 0.0
    if t < 10.0:
        return 2.0, np.deg2rad(10.0), 0.0, 0.0
    if t < 12.0:
        return 2.0, 0.0, np.deg2rad(-10.0), 0.0
    if t < 15.0:
        return 2.0, 0.0, 0.0, np.deg2rad(45.0)
    return 1.0, 0.0, 0.0, np.deg2rad(45.0)


ARM_TIME = 0.5


def quaternion_to_euler(q: np.ndarray) -> np.ndarray:
    """Z-Y-X Euler angles [roll, pitch, yaw] of a scalar-first quaternion."""
    w, x, y, z = q
    return np.array([
        np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
        np.arcsin(np.clip(2.0 * (w * y - x * z), -1.0, 1.0)),
        np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
    ])


def motor_loads(thrusts: np.ndarray) -> tuple[list[Force], list[Torque]]:
    """Thrust along +z_b at each motor, plus the summed yaw reaction torque."""
    forces = [
        Force(
            application_point=Vector(MOTOR_POSITIONS[i], CoordinateSystem.BODY),
            force=Vector([0.0, 0.0, thrusts[i]], CoordinateSystem.BODY),
        )
        for i in range(4)
    ]
    # Blade drag opposes the spin, so the airframe feels -spin * c * F
    reaction = float(np.sum(-SPIN_DIRECTIONS * DRAG_THRUST_RATIO * thrusts))
    return forces, [Torque(Vector([0.0, 0.0, reaction], CoordinateSystem.BODY))]


def rotor_drag(drone: RigidBody) -> Force:
    v_b = drone.rotation_matrix.T @ drone.velocity
    return Force(_BODY_ORIGIN, Vector([-MASS * ROTOR_DRAG * v_b[0], -MASS * ROTOR_DRAG * v_b[1], 0.0],
                                      CoordinateSystem.BODY))


def ground_reaction(drone: RigidBody, thrusts: np.ndarray) -> list[Force]:
    """Normal force keeping a grounded drone from sinking below z = 0."""
    if drone.position[2] > 0.0 or drone.velocity[2] > 0.0:
        return []
    lift = (drone.rotation_matrix @ np.array([0.0, 0.0, np.sum(thrusts)]))[2]
    normal = MASS * GRAVITY - lift
    if normal <= 0.0:
        return []
    return [Force(_BODY_ORIGIN, Vector([0.0, 0.0, normal], CoordinateSystem.WORLD))]


def clamp_to_ground(drone: RigidBody) -> None:
    state = drone.get_state()
    if state[2] < 0.0:
        state[2] = 0.0
        state[3:6] = 0.0     # inelastic, no sliding
        state[10:13] = 0.0
        drone.set_state(state)


class Progress:
    """Single-line progress report on stderr, redrawn at most every `interval` seconds."""

    def __init__(self, n_steps: int, interval: float = 0.2):
        self.n_steps = n_steps
        self.interval = interval
        self.start = time.perf_counter()
        self.last = -np.inf

    def update(self, k: int, t: float, altitude: float, force: bool = False) -> None:
        now = time.perf_counter()
        if not force and now - self.last < self.interval:
            return
        self.last = now
        frac = (k + 1) / self.n_steps
        elapsed = now - self.start
        eta = elapsed * (1.0 - frac) / frac
        bar = "#" * int(30 * frac)
        sys.stderr.write(f"\r[{bar:<30}] {100 * frac:5.1f}%  t={t:6.2f}s  alt={altitude:6.2f}m  "
                         f"wall {elapsed:5.1f}s  eta {eta:5.1f}s ")
        sys.stderr.flush()

    def close(self) -> None:
        sys.stderr.write("\n")
        sys.stderr.flush()


def simulate(
    duration: float = 20.0,
    dll_path: str | Path = DEFAULT_DLL_PATH,
    noise: SensorNoise | None = None,
    seed: int = 0,
    updates: Updates | None = None,
    progress: bool = True,
) -> dict[str, np.ndarray]:
    """Fly the setpoint profile and return the log, one row per controller step."""
    noise = noise or SensorNoise()
    updates = updates or Updates()
    rng = np.random.default_rng(seed)
    fc = ControlSystemDLL(dll_path, expected_params_hash=params_hash(PARAMS))
    fc.init()
    fc.enable_flight_accel_update(updates.flight_accel)

    drone = RigidBody(inertia_body=INERTIA, mass=MASS, cog_position=_BODY_ORIGIN)
    solver = RK4()
    solver.register(drone)
    gravity = Force(_BODY_ORIGIN, Vector([0.0, 0.0, -MASS * GRAVITY], CoordinateSystem.WORLD))
    g_n = np.array([0.0, 0.0, -GRAVITY])

    def white(sigma: float, size: int = 3) -> np.ndarray:
        return rng.normal(0.0, sigma, size) if sigma > 0.0 else np.zeros(size)

    thrusts = np.zeros(4)
    accel = np.array([0.0, 0.0, GRAVITY])   # at rest before the first sample
    armed = False
    log: dict[str, list] = {k: [] for k in (
        "time", "setpoint", "position", "velocity", "euler",
        "position_est", "velocity_est", "euler_est", "bias_gyro_est", "thrusts", "accel",
    )}

    n_steps = int(round(duration / DT))
    bar = Progress(n_steps) if progress else None

    for k in range(n_steps):
        t = k * DT
        if bar:
            bar.update(k, t, drone.position[2])

        # Controller: consumes every sample pushed up to the previous step
        if k % CONTROL_EVERY == 0:
            if not armed and t >= ARM_TIME:
                fc.arm(True)
                armed = True
            sp = setpoint(t)
            fc.set_setpoint(*sp)
            fc.step()
            thrusts = np.clip(fc.motor_thrusts(), 0.0, FT_MAX)

            est = fc.state()
            log["time"].append(t)
            log["setpoint"].append(sp)
            log["position"].append(drone.position)
            log["velocity"].append(drone.velocity)
            log["euler"].append(quaternion_to_euler(drone.orientation))
            log["position_est"].append(est["position"])
            log["velocity_est"].append(est["speed"])
            log["euler_est"].append(quaternion_to_euler(est["orientation"]))
            log["bias_gyro_est"].append(est["bias_gyro"])
            log["thrusts"].append(thrusts)
            log["accel"].append(accel)   # latest sample the DLL consumed

        # Loads are held constant over the step, so sample the IMU with them applied
        forces, torques = motor_loads(thrusts)
        drone.apply_forces(forces + [gravity, rotor_drag(drone)] + ground_reaction(drone, thrusts))
        drone.apply_torques(torques)

        R_nb = drone.rotation_matrix
        accel = (drone.get_acceleration(_BODY_ORIGIN).components - R_nb.T @ g_n
                 + noise.accel_bias + white(noise.sigma_accel))
        gyro = (drone.get_rotation_speed(_BODY_ORIGIN).components
                + noise.gyro_bias + white(noise.sigma_gyro))
        fc.push_imu(k * IMU_PERIOD_US, accel, gyro)

        if k % MAG_BARO_EVERY == 0:
            mag = R_nb.T @ (MAG_FIELD_N / np.linalg.norm(MAG_FIELD_N)) + white(noise.sigma_mag)
            baro = drone.position[2] + white(noise.sigma_baro, 1)[0]
            if updates.mag:
                fc.push_mag(mag)
            if updates.baro:
                fc.push_baro(baro)
        if k % GPS_EVERY == 0:
            # Drawn even when not pushed: keeps the noise of the other sensors identical
            gps_pos = drone.position + white(noise.sigma_gps)
            gps_vel = drone.velocity + white(noise.sigma_gps_vel)
            if updates.gps:
                fc.push_gps(gps_pos, gps_vel)

        solver.step(DT)
        clamp_to_ground(drone)

    if bar:
        bar.update(n_steps - 1, duration, drone.position[2], force=True)
        bar.close()

    result ={key: np.asarray(v) for key, v in log.items()}
    result["gyro_bias"] = noise.gyro_bias
    return result


def print_summary(log: dict[str, np.ndarray]) -> None:
    """Tracking and estimation errors over each setpoint segment's last second."""
    t, sp = log["time"], log["setpoint"]
    print(f"\n{'segment end':>12}{'alt err':>10}{'roll err':>10}{'pitch err':>11}{'yaw err':>10}"
          f"{'alt est err':>13}{'att est err':>13}")
    print(f"{'[s]':>12}{'[m]':>10}{'[deg]':>10}{'[deg]':>11}{'[deg]':>10}{'[m]':>13}{'[deg]':>13}")
    changes = np.flatnonzero(np.any(np.diff(sp, axis=0) != 0.0, axis=1)) + 1
    ends = [*t[changes], t[-1] + 1e-9]
    for end in ends:
        window = (t >= end - 1.0) & (t < end)
        if not np.any(window):
            continue
        alt = np.mean(np.abs(log["position"][window, 2] - sp[window, 0]))
        att = np.rad2deg(np.mean(np.abs(log["euler"][window] - sp[window, 1:4]), axis=0))
        alt_est = np.mean(np.abs(log["position_est"][window, 2] - log["position"][window, 2]))
        att_est = np.rad2deg(np.max(np.mean(np.abs(log["euler_est"][window] - log["euler"][window]), axis=0)))
        print(f"{end:>12.2f}{alt:>10.3f}{att[0]:>10.2f}{att[1]:>11.2f}{att[2]:>10.2f}"
              f"{alt_est:>13.3f}{att_est:>13.2f}")
    bias_err = np.rad2deg(log["bias_gyro_est"][-1] - log["gyro_bias"])
    print(f"\nfinal gyro bias error [deg/s]: {np.array2string(bias_err, precision=3)}")


def plot_acceleration(log: dict[str, np.ndarray], out_dir: Path = OUTPUT_DIR) -> Path:
    """Measured specific force per body axis, and its magnitude against the ESKF gate."""
    import matplotlib.pyplot as plt

    t, accel = log["time"], log["accel"]
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.suptitle("Measured acceleration (IMU specific force, body frame)")

    for i, name in enumerate("xyz"):
        axes[0].plot(t, accel[:, i], linewidth=0.9, label=f"a_{name}")
    axes[0].set_ylabel("acceleration [m/s²]")

    axes[1].fill_between(t, GRAVITY - ACCEL_GATE, GRAVITY + ACCEL_GATE,
                         color="tab:gray", alpha=0.25, label="ACCEL_GATE: update runs")
    axes[1].axhline(GRAVITY, color="black", linewidth=0.6, alpha=0.6, label="g")
    axes[1].plot(t, np.linalg.norm(accel, axis=1), linewidth=0.9, color="tab:purple", label="|a|")
    axes[1].set_ylabel("magnitude [m/s²]")
    axes[1].set_xlabel("time [s]")

    for ax in axes:
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=8, ncol=2)
    fig.tight_layout()

    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / "acceleration.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


def plot(log: dict[str, np.ndarray], out_dir: Path = OUTPUT_DIR) -> Path:
    import matplotlib.pyplot as plt

    t, sp = log["time"], log["setpoint"]
    fig, axes = plt.subplots(7, 1, figsize=(10, 18), sharex=True)
    fig.suptitle("sim_interface.dll vs rigid body")

    axes[0].plot(t, sp[:, 0], "--", label="setpoint")
    axes[0].plot(t, log["position"][:, 2], label="true")
    axes[0].plot(t, log["position_est"][:, 2], ":", label="estimate")
    axes[0].set_ylabel("altitude [m]")

    # No x / y setpoint: the controller only holds altitude and attitude
    for i, name in enumerate("xy"):
        ax = axes[1 + i]
        ax.plot(t, log["position"][:, i], color="tab:orange", label="true")
        ax.plot(t, log["position_est"][:, i], ":", color="tab:green", label="estimate")
        ax.set_ylabel(f"{name} position [m]")

    # Linear speed on a secondary (right) axis of each position panel
    for ax, axis_idx, name in zip(axes[:3], (2, 0, 1), ("v_z", "v_x", "v_y")):
        ax_v = ax.twinx()
        ax_v.plot(t, log["velocity"][:, axis_idx], color="tab:red", linewidth=0.8,
                  alpha=0.8, label=f"{name} true")
        ax_v.plot(t, log["velocity_est"][:, axis_idx], ":", color="tab:purple", linewidth=0.8,
                  alpha=0.8, label=f"{name} estimate")
        ax_v.set_ylabel(f"{name} [m/s]")
        # One legend per panel covering both axes
        h1, l1 = ax.get_legend_handles_labels()
        h2, l2 = ax_v.get_legend_handles_labels()
        ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=8, ncol=2)

    for i, name in enumerate(("roll", "pitch", "yaw")):
        ax = axes[3 + i]
        ax.plot(t, np.rad2deg(sp[:, 1 + i]), "--", label="setpoint")
        ax.plot(t, np.rad2deg(log["euler"][:, i]), label="true")
        ax.plot(t, np.rad2deg(log["euler_est"][:, i]), ":", label="estimate")
        ax.set_ylabel(f"{name} [deg]")

    for i in range(4):
        axes[6].plot(t, log["thrusts"][:, i], linewidth=0.9, label=f"M{i + 1}")
    axes[6].axhline(MASS * GRAVITY / 4.0, color="black", linewidth=0.6, alpha=0.5, label="hover")
    axes[6].set_ylabel("thrust [N]")
    axes[6].set_xlabel("time [s]")

    for ax in axes:
        ax.grid(True, alpha=0.3)
    for ax in axes[3:]:
        ax.legend(loc="upper right", fontsize=8, ncol=2)
    fig.tight_layout()

    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / "closed_loop.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


# ---------------------------------------------------------------------------
# Interactive HTML versions of the plots above (plotly). Panels share the time
# axis, so zooming one zooms all; legend entries toggle a series in every panel.
# ---------------------------------------------------------------------------
_SERIES_STYLE = {
    "setpoint": dict(color="#1f77b4", dash="dash"),
    "true": dict(color="#ff7f0e", dash="solid"),
    "estimate": dict(color="#2ca02c", dash="dot"),
}
_MOTOR_COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728"]


def _write_html(fig, out_dir: Path, name: str) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"{name}.html"
    # Embeds plotly.js (~4.5 MB) so the file also opens offline
    fig.write_html(path, include_plotlyjs=True)
    return path


def plot_html(log: dict[str, np.ndarray], out_dir: Path = OUTPUT_DIR) -> Path:
    """Interactive version of plot(): altitude, roll, pitch, yaw and motor thrusts."""
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    t, sp = log["time"], log["setpoint"]
    labels = ["altitude [m]", "x position [m]", "y position [m]",
              "roll [deg]", "pitch [deg]", "yaw [deg]", "thrust [N]"]
    fig = make_subplots(rows=7, cols=1, shared_xaxes=True, vertical_spacing=0.02)

    # (setpoint, true, estimate) per panel; x / y have no setpoint
    panels = [
        (sp[:, 0], log["position"][:, 2], log["position_est"][:, 2]),
        (None, log["position"][:, 0], log["position_est"][:, 0]),
        (None, log["position"][:, 1], log["position_est"][:, 1]),
        *[
            (np.rad2deg(sp[:, 1 + i]), np.rad2deg(log["euler"][:, i]), np.rad2deg(log["euler_est"][:, i]))
            for i in range(3)
        ],
    ]
    for row, values in enumerate(panels, start=1):
        for (name, style), y in zip(_SERIES_STYLE.items(), values):
            if y is None:
                continue
            fig.add_trace(go.Scatter(
                x=t, y=y, name=name, legendgroup=name, showlegend=row == 1,
                mode="lines", line=dict(width=1.5, **style),
            ), row=row, col=1)

    thrust_row = len(labels)
    for i in range(4):
        fig.add_trace(go.Scatter(
            x=t, y=log["thrusts"][:, i], name=f"M{i + 1}", legendgroup="motors",
            mode="lines", line=dict(width=1, color=_MOTOR_COLORS[i]),
        ), row=thrust_row, col=1)
    fig.add_hline(y=MASS * GRAVITY / 4.0, line=dict(color="black", width=0.8, dash="dot"),
                  annotation_text="hover", annotation_position="bottom right", row=thrust_row, col=1)

    for row, label in enumerate(labels, start=1):
        fig.update_yaxes(title_text=label, row=row, col=1)
    fig.update_xaxes(title_text="time [s]", row=thrust_row, col=1)
    fig.update_layout(title="sim_interface.dll vs rigid body", height=1800,
                      hovermode="x unified", template="plotly_white")
    return _write_html(fig, out_dir, "closed_loop")


def plot_acceleration_html(log: dict[str, np.ndarray], out_dir: Path = OUTPUT_DIR) -> Path:
    """Interactive version of plot_acceleration(): per-axis specific force and its magnitude."""
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    t, accel = log["time"], log["accel"]
    fig = make_subplots(rows=2, cols=1, shared_xaxes=True, vertical_spacing=0.06)

    for i, name in enumerate("xyz"):
        fig.add_trace(go.Scatter(x=t, y=accel[:, i], name=f"a_{name}", mode="lines",
                                 line=dict(width=1, color=_MOTOR_COLORS[i])), row=1, col=1)

    fig.add_hrect(y0=GRAVITY - ACCEL_GATE, y1=GRAVITY + ACCEL_GATE, fillcolor="gray", opacity=0.2,
                  line_width=0, annotation_text="ACCEL_GATE: update runs",
                  annotation_position="top left", row=2, col=1)
    fig.add_hline(y=GRAVITY, line=dict(color="black", width=0.8), row=2, col=1)
    fig.add_trace(go.Scatter(x=t, y=np.linalg.norm(accel, axis=1), name="|a|", mode="lines",
                             line=dict(width=1, color="#9467bd")), row=2, col=1)

    fig.update_yaxes(title_text="acceleration [m/s²]", row=1, col=1)
    fig.update_yaxes(title_text="magnitude [m/s²]", row=2, col=1)
    fig.update_xaxes(title_text="time [s]", row=2, col=1)
    fig.update_layout(title="Measured acceleration (IMU specific force, body frame)", height=750,
                      hovermode="x unified", template="plotly_white")
    return _write_html(fig, out_dir, "acceleration")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--dll", type=Path, default=DEFAULT_DLL_PATH)
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--no-noise", action="store_true", help="ideal sensors")
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument("--no-progress", action="store_true", help="hide the progress bar")
    parser.add_argument("--no-gps-update", action="store_true", help="never push GPS fixes")
    parser.add_argument("--no-mag-update", action="store_true", help="never push magnetometer readings")
    parser.add_argument("--no-baro-update", action="store_true", help="never push barometer readings")
    parser.add_argument("--no-flight-accel-update", action="store_true",
                        help="no accelerometer update")
    args = parser.parse_args()

    updates = Updates(gps=not args.no_gps_update, mag=not args.no_mag_update,
                      baro=not args.no_baro_update, flight_accel=not args.no_flight_accel_update)
    disabled = [name for name, on in vars(updates).items() if not on]
    if disabled:
        print(f"updates disabled: {', '.join(disabled)}")
    log = simulate(args.duration, args.dll, SensorNoise.ideal() if args.no_noise else None,
                   updates=updates, progress=not args.no_progress)
    print_summary(log)
    if not args.no_plot:
        print("\nwriting plots...", flush=True)
        print(f"saved {plot(log)}")
        print(f"saved {plot_acceleration(log)}")
        print(f"saved {plot_html(log)}")
        print(f"saved {plot_acceleration_html(log)}")


if __name__ == "__main__":
    main()
