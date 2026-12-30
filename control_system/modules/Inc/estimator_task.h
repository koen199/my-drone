#ifndef ESTIMATOR_TASK_H
#define ESTIMATOR_TASK_H

#include <stdint.h>
#include "eskf.h"
#include "imu_types.h"

//On the STM32: call after MX_GPIO_Init and MX_SPI1_Init
int estimator_task_init(void);

//Call repeatedly from the main loop
int estimator_task_run(void);

//Accel update. Default on, also after estimator_task_init.
void estimator_task_enable_flight_accel_update(int enable);

const EskState_t *estimator_task_get_state(void);
const mat *estimator_task_get_covariance(void);

//Latest gyro sample minus the estimated bias [rad/s], body frame
vec3 estimator_task_get_angular_rate(void);

//Sum of the IMU sample intervals since the filter started [us]. Wraps after ~71 minutes.
uint32_t estimator_task_get_time_us(void);
const ImuSample_t *estimator_task_get_last_imu_sample(void);

#endif
