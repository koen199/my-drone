#include "unity.h"
#include "control.h"
#include "control_params.h"
#include <math.h>

void setUp(void) {}
void tearDown(void) {}

static const quat IDENTITY = {.w = 1.0f, .u = {0, 0, 0}};

void test_control_altitude_proportional(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, KP_ALT * 0.2f, control_altitude(1.2f, 1.0f));
}

void test_control_altitude_saturates(void)
{
    TEST_ASSERT_EQUAL_FLOAT(VZ_MAX, control_altitude(100.0f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(VZ_MIN, control_altitude(-100.0f, 0.0f));
}

void test_control_attitude_zero_error(void)
{
    const quat q = quat_from_axis_angle((vec3){0.1f, -0.2f, 0.3f});
    // Same attitude as the setpoint, built the other way round: Z-Y-X Euler of q
    const float w = q.w, x = q.u.x, y = q.u.y, z = q.u.z;
    const float roll  = atan2f(2*(w*x + y*z), 1 - 2*(x*x + y*y));
    const float pitch = asinf(2*(w*y - z*x));
    const float yaw   = atan2f(2*(w*z + x*y), 1 - 2*(y*y + z*z));

    vec3 omega;
    TEST_ASSERT_EQUAL_INT(0, control_attitude(q, roll, pitch, yaw, &omega));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, omega.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, omega.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, omega.z);
}

void test_control_attitude_roll_error(void)
{
    vec3 omega;
    control_attitude(IDENTITY, 0.1f, 0.0f, 0.0f, &omega);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, KP_ATT_X * sinf(0.1f), omega.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, omega.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, omega.z);
}

void test_control_attitude_pitch_and_yaw_signs(void)
{
    vec3 omega;
    control_attitude(IDENTITY, 0.0f, -0.1f, 0.0f, &omega);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -KP_ATT_Y * sinf(0.1f), omega.y);

    control_attitude(IDENTITY, 0.0f, 0.0f, 0.2f, &omega);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, KP_ATT_Z * sinf(0.2f), omega.z);
}

void test_control_attitude_error_is_in_body_frame(void)
{
    // Yawed 90 degrees, setpoint adds a roll about the body x axis
    const quat q = quat_from_axis_angle((vec3){0, 0, 1.57079633f});
    vec3 omega;
    control_attitude(q, 0.1f, 0.0f, 1.57079633f, &omega);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, KP_ATT_X * sinf(0.1f), omega.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, omega.y);
}

void test_control_attitude_180deg_is_finite(void)
{
    vec3 omega;
    TEST_ASSERT_EQUAL_INT(0, control_attitude(IDENTITY, 0.0f, 0.0f, 3.14159265f, &omega));

    TEST_ASSERT_FALSE(isnan(omega.x) || isnan(omega.y) || isnan(omega.z));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, omega.z);
}

void test_control_rate_scales_by_inertia(void)
{
    Pid_t pid[3];
    pid_init(&pid[0], 2.0f, 0, 0, 1, 1);
    pid_init(&pid[1], 2.0f, 0, 0, 1, 1);
    pid_init(&pid[2], 2.0f, 0, 0, 1, 1);

    const vec3 T = control_rate(pid, (vec3){1, -1, 0.5f}, (vec3){0, 0, 0}, 0.01f);

    TEST_ASSERT_FLOAT_WITHIN(1e-7f,  2.0f * DRONE_INERTIA_XX, T.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, -2.0f * DRONE_INERTIA_YY, T.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f,  1.0f * DRONE_INERTIA_ZZ, T.z);
}

void test_control_vertical_speed_scales_by_mass(void)
{
    Pid_t pid;
    pid_init(&pid, 3.0f, 0, 0, 20, 1);
    pid_reset(&pid, 9.81f);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, DRONE_MASS * (3.0f * 0.5f + 9.81f),
                             control_vertical_speed(&pid, 0.5f, 0.0f, 0.0f));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_control_altitude_proportional);
    RUN_TEST(test_control_altitude_saturates);
    RUN_TEST(test_control_attitude_zero_error);
    RUN_TEST(test_control_attitude_roll_error);
    RUN_TEST(test_control_attitude_pitch_and_yaw_signs);
    RUN_TEST(test_control_attitude_error_is_in_body_frame);
    RUN_TEST(test_control_attitude_180deg_is_finite);
    RUN_TEST(test_control_rate_scales_by_inertia);
    RUN_TEST(test_control_vertical_speed_scales_by_mass);
    return UNITY_END();
}
