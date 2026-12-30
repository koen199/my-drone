#include <stdint.h>
#include "control_task.h"
#include "estimator_task.h"
#include "icm42670p.h"
#include "packet.h"
#include "sensors_icm.h"
#include "serial.h"
#include "state_log.h"

//Must match LOG_STRUCT and LOG_FIELDS in tools/serial_monitor.py
typedef struct{
    uint32_t seq;        //also counts dropped records
    uint32_t time_us;
    quat orientation;
    vec3 position;       //[m]
    vec3 speed;          //[m/s]
    vec3 angular_rate;   //[rad/s]
    float thrust[4];     //[N]
    float pressure;      //[Pa]
    vec3 imu_acceleration;   //[m/s^2], raw
    vec3 imu_angular_rate;   //[rad/s], raw
    vec3 bias_accelerometer; //[m/s^2], estimated
    vec3 bias_gyro;          //[rad/s], estimated
} LogRec;
_Static_assert(sizeof(LogRec) <= PACKET_MAX_PAYLOAD, "LogRec too big for one packet");

void state_log_send(void)
{
    static uint32_t seq = 0;
    const EskState_t *s = estimator_task_get_state();
    const float *thrust = control_task_get_motor_thrusts();
    const ImuSample_t *imu_sample = estimator_task_get_last_imu_sample(); 
    const LogRec rec = {
        .seq = seq++,
        .time_us = estimator_task_get_time_us(),
        .orientation = s->orientation,
        .position = s->position,
        .speed = s->speed,
        .angular_rate = estimator_task_get_angular_rate(),
        .thrust = {thrust[0], thrust[1], thrust[2], thrust[3]},
        .pressure = sensors_icm_get_pressure(),
        .imu_acceleration = imu_sample->accel,
        .imu_angular_rate = imu_sample->gyro,
        .bias_accelerometer = s->bias_accelerometer,
        .bias_gyro = s->bias_gyro,
    };
    serial_send(SERIAL_TYPE_LOG, &rec, sizeof(rec));
}
