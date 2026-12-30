#include "unity.h"
#include "estimator_task.h"
#include "sensors.h"
#include <math.h>

/* ---------- Fake sensors.h implementation ---------- */

#define FAKE_MAX_SAMPLES 64
static ImuSample_t fake_imu[FAKE_MAX_SAMPLES];
static int fake_imu_count = 0;
static int fake_imu_next = 0;
static vec3 fake_gps;
static vec3 fake_gps_velocity;
static int fake_gps_new = 0;
static vec3 fake_mag;
static int fake_mag_new = 0;
static float fake_baro;
static int fake_baro_new = 0;
static int fake_init_result = 0;

int sensors_init(void)
{
    fake_imu_count = 0;
    fake_imu_next = 0;
    fake_gps_new = 0;
    fake_mag_new = 0;
    fake_baro_new = 0;
    return fake_init_result;
}

int sensors_read_imu(ImuSample_t *out, int max_samples)
{
    int n = 0;
    while(n < max_samples && fake_imu_next < fake_imu_count){
        out[n++] = fake_imu[fake_imu_next++];
    }
    return n;
}

int sensors_read_gps(vec3 *position, vec3 *velocity)
{
    if(!fake_gps_new) return 0;
    fake_gps_new = 0;
    *position = fake_gps;
    *velocity = fake_gps_velocity;
    return 1;
}

int sensors_read_mag(vec3 *field)
{
    if(!fake_mag_new) return 0;
    fake_mag_new = 0;
    *field = fake_mag;
    return 1;
}

int sensors_read_baro(float *altitude)
{
    if(!fake_baro_new) return 0;
    fake_baro_new = 0;
    *altitude = fake_baro;
    return 1;
}

static void push_mag(vec3 field)
{
    fake_mag = field;
    fake_mag_new = 1;
}

static void push_baro(float altitude)
{
    fake_baro = altitude;
    fake_baro_new = 1;
}

static void push_imu(uint16_t timestamp, vec3 accel, vec3 gyro)
{
    ImuSample_t s = {.accel = accel, .gyro = gyro, .temperature = 25.0f, .timestamp = timestamp};
    fake_imu[fake_imu_count++] = s;
}

static void push_gps(vec3 position, vec3 velocity)
{
    fake_gps = position;
    fake_gps_velocity = velocity;
    fake_gps_new = 1;
}

static const vec3 LEVEL = {0.0f, 0.0f, GRAVITY_MAGNITUDE};
static const vec3 NO_ROTATION = {0.0f, 0.0f, 0.0f};

static float rotation_angle(quat q)
{
    return 2.0f * atan2f(vec3_length(q.u), q.w);
}

void setUp(void)
{
    fake_init_result = 0;
    TEST_ASSERT_EQUAL_INT(0, estimator_task_init());
}
void tearDown(void) {}

/* ---------- Tests ---------- */

void test_estimator_task_init_reports_sensor_failure(void)
{
    fake_init_result = -1;
    TEST_ASSERT_EQUAL_INT(-1, estimator_task_init());
}

void test_estimator_task_first_sample_only_starts_the_filter(void)
{
    push_imu(1000, LEVEL, (vec3){0, 0, 100.0f});
    estimator_task_run();

    const EskState_t *s = estimator_task_get_state();
    TEST_ASSERT_EQUAL_FLOAT(1.0f, s->orientation.w);
    TEST_ASSERT_EQUAL_FLOAT(SIGMA_INIT_POS * SIGMA_INIT_POS,
                            MAT_AT(estimator_task_get_covariance(), IDX_P, IDX_P));
}

void test_estimator_task_timestamp_wrap(void)
{
    //65530 -> 10 is a 16 us gap after the wrap
    push_imu(65530, LEVEL, NO_ROTATION);
    push_imu(10,    LEVEL, (vec3){0, 0, 100.0f});
    estimator_task_run();

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 100.0f * 16e-6f, rotation_angle(estimator_task_get_state()->orientation));
}

void test_estimator_task_time_and_angular_rate(void)
{
    push_imu(65530, LEVEL, NO_ROTATION);
    push_imu(10,    LEVEL, NO_ROTATION);
    push_imu(1010,  LEVEL, (vec3){0.5f, 0, 0});
    estimator_task_run();

    TEST_ASSERT_EQUAL_UINT32(1016, estimator_task_get_time_us());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f - estimator_task_get_state()->bias_gyro.x,
                             estimator_task_get_angular_rate().x);
}

void test_estimator_task_spreads_backlog_over_calls(void)
{
    for(int k = 0; k < 40; k++){
        push_imu((uint16_t)(k * 625), LEVEL, (vec3){0, 0, 1.0f});
    }

    //16 samples per call. The first sample only starts the filter, so it adds no time.
    estimator_task_run();
    TEST_ASSERT_EQUAL_UINT32(15 * 625, estimator_task_get_time_us());
    estimator_task_run();
    TEST_ASSERT_EQUAL_UINT32(31 * 625, estimator_task_get_time_us());
    estimator_task_run();
    TEST_ASSERT_EQUAL_UINT32(39 * 625, estimator_task_get_time_us());

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 39 * 625e-6f * 1.0f, rotation_angle(estimator_task_get_state()->orientation));
}

void test_estimator_task_gps_ignored_before_filter_started(void)
{
    push_gps((vec3){10, 0, 0}, (vec3){1, 0, 0});
    estimator_task_run();
    push_imu(0, LEVEL, NO_ROTATION);
    estimator_task_run();

    TEST_ASSERT_EQUAL_FLOAT(0.0f, estimator_task_get_state()->position.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, estimator_task_get_state()->speed.x);
}

void test_estimator_task_applies_gps(void)
{
    //Fresh filter: P has no position-velocity correlation, so each update only moves its own state
    push_imu(0, LEVEL, NO_ROTATION);
    estimator_task_run();
    push_gps((vec3){10, 0, 0}, (vec3){1, 0, 0});
    estimator_task_run();

    const float k = (SIGMA_INIT_POS * SIGMA_INIT_POS)
                  / (SIGMA_INIT_POS * SIGMA_INIT_POS + SIGMA_GPS_POS_X * SIGMA_GPS_POS_X);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f * k, estimator_task_get_state()->position.x);
    const float k_v = (SIGMA_INIT_VEL * SIGMA_INIT_VEL)
                    / (SIGMA_INIT_VEL * SIGMA_INIT_VEL + SIGMA_GPS_VEL_XY * SIGMA_GPS_VEL_XY);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f * k_v, estimator_task_get_state()->speed.x);
}

void test_estimator_task_applies_mag(void)
{
    push_imu(0, LEVEL, NO_ROTATION);
    estimator_task_run();
    push_mag(quat_rotate_vector(MAG_FIELD_N, quat_from_axis_angle((vec3){0, 0, -0.3f})));
    estimator_task_run();

    TEST_ASSERT_TRUE(estimator_task_get_state()->orientation.u.z > 0.0f);
}

void test_estimator_task_baro_ignored_before_filter_started(void)
{
    push_baro(5.0f);
    estimator_task_run();
    push_imu(0, LEVEL, NO_ROTATION);
    estimator_task_run();

    TEST_ASSERT_EQUAL_FLOAT(0.0f, estimator_task_get_state()->position.z);
}

void test_estimator_task_applies_baro(void)
{
    push_imu(0, LEVEL, NO_ROTATION);
    estimator_task_run();
    push_baro(5.0f);
    estimator_task_run();

    const float k = (SIGMA_INIT_POS * SIGMA_INIT_POS)
                  / (SIGMA_INIT_POS * SIGMA_INIT_POS + SIGMA_BARO * SIGMA_BARO);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f * k, estimator_task_get_state()->position.z);
}

//A 2 degree tilt seen by the accelerometer, |a| = g so the gate passes. No gyro rate, so only
//the accelerometer update can rotate the estimate.
static float orientation_after_tilted_accel_readings(void)
{
    const float tilt = 2.0f * PI / 180.0f;
    const vec3 tilted = {GRAVITY_MAGNITUDE * sinf(tilt), 0.0f, GRAVITY_MAGNITUDE * cosf(tilt)};
    for(int i = 0; i <= ACCEL_UPDATE_EVERY_N_SAMPLES; i++){
        push_imu((uint16_t)(i * IMU_PERIOD_US), tilted, NO_ROTATION);
    }
    estimator_task_run();
    return rotation_angle(estimator_task_get_state()->orientation);
}

void test_estimator_task_accel_update_runs(void)
{
    TEST_ASSERT_TRUE(orientation_after_tilted_accel_readings() > 1e-5f);
}

void test_estimator_task_flight_accel_update_can_be_disabled(void)
{
    estimator_task_enable_flight_accel_update(0);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, orientation_after_tilted_accel_readings());
}

void test_estimator_task_init_enables_flight_accel_update(void)
{
    estimator_task_enable_flight_accel_update(0);
    TEST_ASSERT_EQUAL_INT(0, estimator_task_init());
    TEST_ASSERT_TRUE(orientation_after_tilted_accel_readings() > 1e-5f);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_estimator_task_baro_ignored_before_filter_started);
    RUN_TEST(test_estimator_task_applies_baro);
    RUN_TEST(test_estimator_task_applies_mag);
    RUN_TEST(test_estimator_task_init_reports_sensor_failure);
    RUN_TEST(test_estimator_task_first_sample_only_starts_the_filter);
    RUN_TEST(test_estimator_task_timestamp_wrap);
    RUN_TEST(test_estimator_task_time_and_angular_rate);
    RUN_TEST(test_estimator_task_spreads_backlog_over_calls);
    RUN_TEST(test_estimator_task_gps_ignored_before_filter_started);
    RUN_TEST(test_estimator_task_applies_gps);
    RUN_TEST(test_estimator_task_accel_update_runs);
    RUN_TEST(test_estimator_task_flight_accel_update_can_be_disabled);
    RUN_TEST(test_estimator_task_init_enables_flight_accel_update);
    return UNITY_END();
}
