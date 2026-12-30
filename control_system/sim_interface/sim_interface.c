#include "sim_interface.h"
#include "estimator_task.h"
#include "control_task.h"
#include "params.h"

const char *sim_params_hash(void)
{
    return PARAMS_HASH;
}

void sim_get_sizes(int *imu_queue_size, int *state_size, int *covariance_dim)
{
    if(imu_queue_size) *imu_queue_size = SIM_IMU_QUEUE_SIZE;
    if(state_size) *state_size = SIM_STATE_SIZE;
    if(covariance_dim) *covariance_dim = ESKF_N;
}

int sim_init(void)
{
    control_task_init();
    return estimator_task_init();
}

int sim_step(void)
{
    if(estimator_task_run() != 0) return -1;
    return control_task_run(estimator_task_get_state(), estimator_task_get_angular_rate(), estimator_task_get_time_us());
}

void sim_set_setpoint(float altitude, float roll, float pitch, float yaw)
{
    const ControlSetpoint_t sp = {.altitude = altitude, .roll = roll, .pitch = pitch, .yaw = yaw};
    control_task_set_setpoint(&sp);
}

void sim_arm(int armed)
{
    control_task_arm(armed);
}

void sim_enable_flight_accel_update(int enable)
{
    estimator_task_enable_flight_accel_update(enable);
}

void sim_get_motor_thrusts(float *out)
{
    const float *thrust = control_task_get_motor_thrusts();
    for(int i = 0; i < 4; i++){
        out[i] = thrust[i];
    }
}

void sim_get_state(float *out)
{
    const EskState_t *s = estimator_task_get_state();
    int i = 0;
    out[i++] = s->position.x;
    out[i++] = s->position.y;
    out[i++] = s->position.z;
    out[i++] = s->speed.x;
    out[i++] = s->speed.y;
    out[i++] = s->speed.z;
    out[i++] = s->orientation.w;
    out[i++] = s->orientation.u.x;
    out[i++] = s->orientation.u.y;
    out[i++] = s->orientation.u.z;
    out[i++] = s->bias_gyro.x;
    out[i++] = s->bias_gyro.y;
    out[i++] = s->bias_gyro.z;
    out[i++] = s->bias_accelerometer.x;
    out[i++] = s->bias_accelerometer.y;
    out[i++] = s->bias_accelerometer.z;
}

int sim_get_covariance(float *out)
{
    const mat *P = estimator_task_get_covariance();
    const int n = P->rows * P->cols;
    for(int i = 0; i < n; i++){
        out[i] = P->data[i];
    }
    return n;
}
