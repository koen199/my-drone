#ifndef CONTROL_H
#define CONTROL_H

#include "vec3.h"
#include "quat.h"
#include "pid.h"

//Returns the vertical speed setpoint [m/s], saturated to [VZ_MIN, VZ_MAX]
float control_altitude(float z_sp, float z_m);

//q_m: body to world. Setpoints in [rad], Z-Y-X order. omega_sp: body frame [rad/s].
int control_attitude(quat q_m, float roll_sp, float pitch_sp, float yaw_sp, vec3 *omega_sp);

//Returns the body torque [N m]. pid: x, y, z axes.
vec3 control_rate(Pid_t pid[3], vec3 omega_sp, vec3 omega_m, float dt);

//Returns the vertical force [N], world frame
float control_vertical_speed(Pid_t *pid, float vz_sp, float vz_m, float dt);

#endif
