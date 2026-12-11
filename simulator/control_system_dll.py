"""
ctypes binding for the compiled flight software (control_system/sim_interface).

The DLL holds the C estimator and controller as global state, so there is one
flight computer per process: sim_init() resets it.

Build it with (from control_system/sim_interface):
    cmake --workflow --preset host

The DLL is compiled with the values in params.toml: loading refuses one built from
different values, so a stale DLL never runs silently.
"""
from __future__ import annotations

import ctypes
from pathlib import Path

import numpy as np

from simulator.params import load_params, params_hash

DEFAULT_DLL_PATH = (
    Path(__file__).resolve().parent.parent
    / "control_system" / "sim_interface" / "build" / "host" / "sim_interface.dll"
)

_STATE_LAYOUT_SIZE = 16   # floats unpacked by state(), see sim_get_state() in sim_interface.c

_f = ctypes.c_float
_float_p = ctypes.POINTER(ctypes.c_float)


class StaleDLLError(RuntimeError):
    """The DLL was compiled from different params.toml values: rebuild it."""


class ControlSystemDLL:
    """Thin wrapper over sim_interface.h. Vectors are numpy arrays in, out."""

    def __init__(self, path: str | Path = DEFAULT_DLL_PATH, expected_params_hash: str | None = None) -> None:
        """expected_params_hash: params_hash() of the values the DLL must be built with,
        default the repo's params.toml."""
        path = Path(path)
        if not path.is_file():
            raise FileNotFoundError(
                f"{path} not found: build it with 'cmake --workflow --preset host' "
                "in control_system/sim_interface"
            )
        lib = ctypes.CDLL(str(path))

        lib.sim_params_hash.restype = ctypes.c_char_p
        lib.sim_params_hash.argtypes = []
        built_with = lib.sim_params_hash().decode()
        expected = expected_params_hash or params_hash(load_params())
        if built_with != expected:
            raise StaleDLLError(
                f"{path.name} was built from other params.toml values (hash {built_with}, "
                f"params.toml is {expected}): rebuild it with 'cmake --workflow --preset host' "
                "in control_system/sim_interface"
            )

        _i_p = ctypes.POINTER(ctypes.c_int)
        lib.sim_get_sizes.restype = None
        lib.sim_get_sizes.argtypes = [_i_p, _i_p, _i_p]
        sizes = [ctypes.c_int() for _ in range(3)]
        lib.sim_get_sizes(*(ctypes.byref(v) for v in sizes))
        self.imu_queue_size, self.state_size, self.covariance_dim = (v.value for v in sizes)
        if self.state_size != _STATE_LAYOUT_SIZE:
            raise StaleDLLError(
                f"sim_get_state() writes {self.state_size} floats, state() unpacks "
                f"{_STATE_LAYOUT_SIZE}: update state() to the new layout in sim_interface.c"
            )

        lib.sim_init.restype = ctypes.c_int
        lib.sim_init.argtypes = []
        lib.sim_step.restype = ctypes.c_int
        lib.sim_step.argtypes = []
        lib.sim_push_imu.restype = ctypes.c_int
        lib.sim_push_imu.argtypes = [ctypes.c_uint32, _f, _f, _f, _f, _f, _f]
        lib.sim_push_gps.restype = None
        lib.sim_push_gps.argtypes = [_f, _f, _f, _f, _f, _f]
        lib.sim_push_mag.restype = None
        lib.sim_push_mag.argtypes = [_f, _f, _f]
        lib.sim_push_baro.restype = None
        lib.sim_push_baro.argtypes = [_f]
        lib.sim_get_state.restype = None
        lib.sim_get_state.argtypes = [_float_p]
        lib.sim_get_covariance.restype = ctypes.c_int
        lib.sim_get_covariance.argtypes = [_float_p]
        lib.sim_set_setpoint.restype = None
        lib.sim_set_setpoint.argtypes = [_f, _f, _f, _f]
        lib.sim_arm.restype = None
        lib.sim_arm.argtypes = [ctypes.c_int]
        lib.sim_enable_flight_accel_update.restype = None
        lib.sim_enable_flight_accel_update.argtypes = [ctypes.c_int]
        lib.sim_get_motor_thrusts.restype = None
        lib.sim_get_motor_thrusts.argtypes = [_float_p]

        self._lib = lib
        self._state_buf = (ctypes.c_float * self.state_size)()
        self._cov_buf = (ctypes.c_float * (self.covariance_dim ** 2))()
        self._thrust_buf = (ctypes.c_float * 4)()

    def init(self) -> None:
        """Clear queued sensor data, restart the filter and disarm."""
        if self._lib.sim_init() != 0:
            raise RuntimeError("sim_init failed")

    def step(self) -> None:
        """Run the estimator on everything pushed so far, then the controller once."""
        if self._lib.sim_step() != 0:
            raise RuntimeError("sim_step failed")

    def push_imu(self, timestamp_us: int, accel: np.ndarray, gyro: np.ndarray) -> None:
        """accel [m/s^2] specific force, gyro [rad/s], both body frame."""
        if self._lib.sim_push_imu(timestamp_us & 0xFFFFFFFF, *map(float, accel), *map(float, gyro)) != 0:
            raise RuntimeError(f"IMU queue full ({self.imu_queue_size} samples): call step() more often")

    def push_gps(self, position: np.ndarray, velocity: np.ndarray) -> None:
        """One GPS fix, world frame (ENU): position [m], velocity [m/s]."""
        self._lib.sim_push_gps(*map(float, position), *map(float, velocity))

    def push_mag(self, field: np.ndarray) -> None:
        self._lib.sim_push_mag(*map(float, field))

    def push_baro(self, altitude: float) -> None:
        self._lib.sim_push_baro(float(altitude))

    def set_setpoint(self, altitude: float, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> None:
        self._lib.sim_set_setpoint(altitude, roll, pitch, yaw)

    def arm(self, armed: bool = True) -> None:
        self._lib.sim_arm(1 if armed else 0)

    def enable_flight_accel_update(self, enable: bool = True) -> None:
        """Accelerometer update. Default on, also after init()."""
        self._lib.sim_enable_flight_accel_update(1 if enable else 0)

    def motor_thrusts(self) -> np.ndarray:
        """(4,) thrust of motors 1..4 [N]."""
        self._lib.sim_get_motor_thrusts(self._thrust_buf)
        return np.array(self._thrust_buf, dtype=float)

    def state(self) -> dict[str, np.ndarray]:
        """Estimated state: position, speed, orientation [w,x,y,z], bias_gyro, bias_accel."""
        self._lib.sim_get_state(self._state_buf)
        s = np.array(self._state_buf, dtype=float)
        return {
            "position": s[0:3],
            "speed": s[3:6],
            "orientation": s[6:10],
            "bias_gyro": s[10:13],
            "bias_accel": s[13:16],
        }

    def covariance(self) -> np.ndarray:
        """(15, 15) error-state covariance."""
        n = self._lib.sim_get_covariance(self._cov_buf)
        return np.array(self._cov_buf[:n], dtype=float).reshape(self.covariance_dim, self.covariance_dim)
