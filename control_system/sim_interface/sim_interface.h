#ifndef SIM_INTERFACE_H
#define SIM_INTERFACE_H

#include <stdint.h>

#if defined(_WIN32) && defined(SIM_INTERFACE_BUILD)
#define SIM_API __declspec(dllexport)
#elif defined(_WIN32)
#define SIM_API __declspec(dllimport)
#else
#define SIM_API __attribute__((visibility("default")))
#endif

#define SIM_IMU_QUEUE_SIZE 256
#define SIM_STATE_SIZE 16   //position[3], speed[3], orientation[4] (w, x, y, z), bias_gyro[3], bias_accel[3]

//PARAMS_HASH of the params.toml values this DLL was compiled with
SIM_API const char *sim_params_hash(void);

//Buffer sizes the caller must use. Any pointer may be NULL.
SIM_API void sim_get_sizes(int *imu_queue_size, int *state_size, int *covariance_dim);

//Clears all queued sensor data and restarts the filter. Returns 0.
SIM_API int sim_init(void);

//Runs the estimator on everything pushed since the last call, then the controller once
SIM_API int sim_step(void);

//timestamp_us is truncated to 16 bits, as the real IMU does.
//Returns -1 if the queue holds SIM_IMU_QUEUE_SIZE samples: call sim_step first.
SIM_API int sim_push_imu(uint32_t timestamp_us,
                         float ax, float ay, float az,
                         float gx, float gy, float gz);

//Each replaces a reading that sim_step has not consumed yet
//GPS: position [m] and velocity [m/s] of one fix, world frame (ENU)
SIM_API void sim_push_gps(float x, float y, float z, float vx, float vy, float vz);
SIM_API void sim_push_mag(float x, float y, float z);
SIM_API void sim_push_baro(float altitude);

//out: SIM_STATE_SIZE floats
SIM_API void sim_get_state(float *out);

//out: 15 x 15 floats, row-major. Returns the number written.
SIM_API int sim_get_covariance(float *out);

//altitude [m], angles [rad]: Z-Y-X Euler
SIM_API void sim_set_setpoint(float altitude, float roll, float pitch, float yaw);

//0 = disarmed (all thrusts 0), else armed. sim_init disarms.
SIM_API void sim_arm(int armed);

//See estimator_task_enable_flight_accel_update
SIM_API void sim_enable_flight_accel_update(int enable);

//out: 4 floats, motor 1..4 [N]
SIM_API void sim_get_motor_thrusts(float *out);

#endif
