#include <stdint.h>
#include <stdio.h>
#include "imu_types.h"
#include "sensors.h"
#include "eskf.h"
#include "estimator_task.h"

#define SAMPLES_PER_READ 16

//Not MAT_DECLARE: "static MAT_DECLARE(...)" would only make the array static
static EskState_t state;
static float P_data[ESKF_N * ESKF_N];
static mat P = {.rows = ESKF_N, .cols = ESKF_N, .data = P_data};

static uint16_t prev_timestamp = 0;
static uint8_t filter_started = 0;   //a flag, because 0 is a valid timestamp
static uint16_t samples_since_accel_update = 0;
static uint8_t flight_accel_update = 1;
static uint32_t time_us = 0;
static ImuSample_t last_processed_imu_sample;
static vec3 angular_rate;
static float baro_height;   //[m], latest barometer reading

static void process_imu_sample(const ImuSample_t *p_imu_sample)
{
    if(!filter_started){
        eskf_init(&state, &P);
        prev_timestamp = p_imu_sample->timestamp;
        filter_started = 1;
        return;
    }
    //The uint16_t cast keeps the difference correct across the 16-bit wrap
    const uint16_t dt_us = (uint16_t)(p_imu_sample->timestamp - prev_timestamp);
    const float dt = dt_us * 1e-6f;
    prev_timestamp = p_imu_sample->timestamp;
    time_us += dt_us;

    eskf_predict(&state, &P, p_imu_sample->accel, p_imu_sample->gyro, dt);
    angular_rate = vec3_subtract(p_imu_sample->gyro, state.bias_gyro);

    if(flight_accel_update && ++samples_since_accel_update >= ACCEL_UPDATE_EVERY_N_SAMPLES){
        samples_since_accel_update = 0;
        eskf_update_accelerometer(&state, &P, p_imu_sample->accel, SIGMA_ACCEL_CORR_FLIGHT);
    }
}

int estimator_task_init(void)
{
    filter_started = 0;
    samples_since_accel_update = 0;
    flight_accel_update = 1;
    time_us = 0;
    angular_rate = (vec3){0.0f, 0.0f, 0.0f};
    return sensors_init();
}

void estimator_task_enable_flight_accel_update(int enable)
{
    flight_accel_update = enable ? 1 : 0;
}

int estimator_task_run(void)
{
    static ImuSample_t samples[SAMPLES_PER_READ];   //512 bytes: too big for the stack
    //One read per call, so a backlog of samples cannot keep the control loop waiting
    const int n = sensors_read_imu(samples, SAMPLES_PER_READ);
    // printf("%d Samples received\r\n", n);
    for(int i = 0; i < n; i++){
        process_imu_sample(&samples[i]);
    }
    if(n > 0) last_processed_imu_sample = samples[n - 1];

    //Before the first IMU sample, eskf_init would overwrite these updates anyway
    vec3 gps_position, gps_velocity;
    if(sensors_read_gps(&gps_position, &gps_velocity) && filter_started){
        eskf_update_gps(&state, &P, gps_position);
        eskf_update_gps_velocity(&state, &P, gps_velocity);
    }

    vec3 mag_field;
    if(sensors_read_mag(&mag_field) && filter_started){
        eskf_update_mag(&state, &P, mag_field);
    }

    if(sensors_read_baro(&baro_height) && filter_started){
        eskf_update_baro(&state, &P, baro_height);
    }
    return 0;
}

const EskState_t *estimator_task_get_state(void)
{
    return &state;
}

vec3 estimator_task_get_angular_rate(void)
{
    return angular_rate;
}

uint32_t estimator_task_get_time_us(void)
{
    return time_us;
}

const mat *estimator_task_get_covariance(void)
{
    return &P;
}

const ImuSample_t *estimator_task_get_last_imu_sample(void)
{
    return &last_processed_imu_sample;
}