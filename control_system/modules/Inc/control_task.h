#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include <stdint.h>
#include "eskf.h"

typedef struct{
    float altitude;   //[m], world z
    float roll;       //[rad]
    float pitch;      //[rad]
    float yaw;        //[rad]
} ControlSetpoint_t;

//Disarmed, setpoint all zeros
int control_task_init(void);

void control_task_set_setpoint(const ControlSetpoint_t *sp);

//While disarmed all thrusts are 0 and the vertical speed integrator holds HOVER_PRELOAD * g
void control_task_arm(int armed);

//omega_m: bias-corrected gyro [rad/s]. time_us: time of the state, may wrap.
//Only computes new outputs when time_us has advanced. Returns 0, or -1 on an internal error.
int control_task_run(const EskState_t *state, vec3 omega_m, uint32_t time_us);

const float *control_task_get_motor_thrusts(void);   //[4] [N]
const float *control_task_get_motor_speeds(void);    //[4] [rad/s]

#endif
