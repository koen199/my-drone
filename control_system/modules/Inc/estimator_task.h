#ifndef ESTIMATOR_TASK_H
#define ESTIMATOR_TASK_H

#include <stdint.h>
#include "eskf.h"

//On the STM32: call after MX_GPIO_Init and MX_SPI1_Init
int estimator_task_init(void);

//Call repeatedly from the main loop
int estimator_task_run(void);

//Call together with control_task_arm. The accelerometer update assumes it measures only
//gravity, which holds on the ground but not in flight: a multirotor's specific force always
//points along body z, so a tilted, accelerating drone would read as level. It therefore runs
//only while disarmed; in flight, GPS velocity and position correct the tilt.
//estimator_task_init disarms.
void estimator_task_arm(int armed);

const EskState_t *estimator_task_state(void);
const mat *estimator_task_covariance(void);

//Latest gyro sample minus the estimated bias [rad/s], body frame
vec3 estimator_task_angular_rate(void);

//Sum of the IMU sample intervals since the filter started [us]. Wraps after ~71 minutes.
uint32_t estimator_task_time_us(void);

#endif
