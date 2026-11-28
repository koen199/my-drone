"""
Closed-loop test of the compiled flight software against the rigid body simulator.

    setpoint -> sim_interface.dll (ESKF + controller) -> motor thrusts
                    ^                                         |
                    '-- IMU / mag / baro / GPS <- RigidBody <-'

Physics and IMU run at 1.6 kHz (the real IMU rate), the DLL is stepped at
400 Hz, magnetometer and barometer arrive at 50 Hz and GPS at 10 Hz. The
airframe below mirrors control_system/modules/Inc/control_params.h; change it
to test the controller against a plant it was not tuned for.

Usage:
    python -m simulator.simulate [--dll PATH] [--duration S] [--no-noise] [--no-plot]
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from simulator.control_system_dll import DEFAULT_DLL_PATH, ControlSystemDLL
from simulator.frames import CoordinateSystem, Force, Torque, Vector
from simulator.rigid_body import RigidBody
from simulator.solvers import RK4

# ---------------------------------------------------------------------------
# Timing
# ---------------------------------------------------------------------------
IMU_PERIOD_US = 625                 # 1.6 kHz, also the physics step
DT = IMU_PERIOD_US * 1e-6
CONTROL_EVERY = 4                   # 400 Hz
MAG_BARO_EVERY = 32                 # 50 Hz
GPS_EVERY = 160                     # 10 Hz

# ---------------------------------------------------------------------------
# Airframe (control_params.h) and environment (eskf.h)
# ---------------------------------------------------------------------------
GRAVITY = 9.81
MASS = 1.0
INERTIA = np.diag([0.010, 0.010, 0.020])
ARM_L1 = 0.08                       # |y| of each motor, roll arm
ARM_L2 = 0.08                       # |x| of each motor, pitch arm
DRAG_THRUST_RATIO = 0.016           # c = kd / kt
FT_MAX = 8.0                        # [N] per motor
MAG_FIELD_N = np.array([0.0, 0.407, -0.914])   # ENU direction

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


@dataclass
class SensorNoise:
    """White noise per sample plus a constant gyro / accel bias. Zero = ideal sensors."""

    sigma_accel: float = 9.81e-4 / np.sqrt(DT)     # [m/s^2], density from eskf.h
    sigma_gyro: float = 1.2e-4 / np.sqrt(DT)       # [rad/s]
    gyro_bias: np.ndarray = field(default_factory=lambda: np.array([0.005, -0.004, 0.003]))
    accel_bias: np.ndarray = field(default_factory=lambda: np.array([0.05, -0.03, 0.04]))
    sigma_gps: float = 0.3                         # [m]
    sigma_baro: float = 0.1                        # [m]
    sigma_mag: float = 0.01                        # of the unit field direction

    @classmethod
    def ideal(cls) -> "SensorNoise":
        return cls(0.0, 0.0, np.zeros(3), np.zeros(3), 0.0, 0.0, 0.0)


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


def simulate(
    duration: float = 20.0,
    dll_path: str | Path = DEFAULT_DLL_PATH,
    noise: SensorNoise | None = None,
    seed: int = 0,
) -> dict[str, np.ndarray]:
    """Fly the setpoint profile and return the log, one row per controller step."""
    noise = noise or SensorNoise()
    rng = np.random.default_rng(seed)
    fc = ControlSystemDLL(dll_path)
    fc.init()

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

    for k in range(int(round(duration / DT))):
        t = k * DT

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
        drone.apply_forces(forces + [gravity] + ground_reaction(drone, thrusts))
        drone.apply_torques(torques)

        R_nb = drone.rotation_matrix
        accel = (drone.get_acceleration(_BODY_ORIGIN).components - R_nb.T @ g_n
                 + noise.accel_bias + white(noise.sigma_accel))
        gyro = (drone.get_rotation_speed(_BODY_ORIGIN).components
                + noise.gyro_bias + white(noise.sigma_gyro))
        fc.push_imu(k * IMU_PERIOD_US, accel, gyro)

        if k % MAG_BARO_EVERY == 0:
            fc.push_mag(R_nb.T @ (MAG_FIELD_N / np.linalg.norm(MAG_FIELD_N)) + white(noise.sigma_mag))
            fc.push_baro(drone.position[2] + white(noise.sigma_baro, 1)[0])
        if k % GPS_EVERY == 0:
            fc.push_gps(drone.position + white(noise.sigma_gps))

        solver.step(DT)
        clamp_to_ground(drone)

    result = {key: np.asarray(v) for key, v in log.items()}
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


ACCEL_GATE = 0.25  # [m/s^2], eskf.h: accel update skipped outside g +/- this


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
    fig, axes = plt.subplots(5, 1, figsize=(10, 13), sharex=True)
    fig.suptitle("sim_interface.dll vs rigid body")

    axes[0].plot(t, sp[:, 0], "--", label="setpoint")
    axes[0].plot(t, log["position"][:, 2], label="true")
    axes[0].plot(t, log["position_est"][:, 2], ":", label="estimate")
    axes[0].set_ylabel("altitude [m]")

    for i, name in enumerate(("roll", "pitch", "yaw")):
        ax = axes[1 + i]
        ax.plot(t, np.rad2deg(sp[:, 1 + i]), "--", label="setpoint")
        ax.plot(t, np.rad2deg(log["euler"][:, i]), label="true")
        ax.plot(t, np.rad2deg(log["euler_est"][:, i]), ":", label="estimate")
        ax.set_ylabel(f"{name} [deg]")

    for i in range(4):
        axes[4].plot(t, log["thrusts"][:, i], linewidth=0.9, label=f"M{i + 1}")
    axes[4].axhline(MASS * GRAVITY / 4.0, color="black", linewidth=0.6, alpha=0.5, label="hover")
    axes[4].set_ylabel("thrust [N]")
    axes[4].set_xlabel("time [s]")

    for ax in axes:
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=8, ncol=2)
    fig.tight_layout()

    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / "closed_loop.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--dll", type=Path, default=DEFAULT_DLL_PATH)
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--no-noise", action="store_true", help="ideal sensors")
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()

    log = simulate(args.duration, args.dll, SensorNoise.ideal() if args.no_noise else None)
    print_summary(log)
    if not args.no_plot:
        print(f"\nsaved {plot(log)}")
        print(f"saved {plot_acceleration(log)}")


if __name__ == "__main__":
    main()
