#include "unity.h"
#include "mixer.h"
#include "control_params.h"
#include <math.h>

void setUp(void) {}
void tearDown(void) {}

void test_mixer_hover_splits_evenly(void)
{
    float thrust[4];
    const int saturated = mixer_allocate(10.0f, (vec3){0, 0, 0}, 1.0f, thrust);

    TEST_ASSERT_EQUAL_INT(0, saturated);
    for(int i = 0; i < 4; i++) TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.5f, thrust[i]);
}

void test_mixer_round_trip(void)
{
    const float Fz = 12.0f;
    const vec3 T = {0.05f, -0.03f, 0.004f};
    float thrust[4];
    TEST_ASSERT_EQUAL_INT(0, mixer_allocate(Fz, T, 1.0f, thrust));

    float F;
    vec3 T_back;
    mixer_forces_to_wrench(thrust, &F, &T_back);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, Fz,  F);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, T.x, T_back.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, T.y, T_back.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, T.z, T_back.z);
}

void test_mixer_positive_yaw_raises_motors_2_and_4(void)
{
    float thrust[4];
    mixer_allocate(10.0f, (vec3){0, 0, 0.01f}, 1.0f, thrust);

    TEST_ASSERT_TRUE(thrust[1] > thrust[0]);
    TEST_ASSERT_TRUE(thrust[3] > thrust[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, thrust[0], thrust[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, thrust[1], thrust[3]);
}

void test_mixer_tilt_raises_total_thrust(void)
{
    float thrust[4];
    mixer_allocate(10.0f, (vec3){0, 0, 0}, 0.8f, thrust);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 12.5f, thrust[0] + thrust[1] + thrust[2] + thrust[3]);
}

void test_mixer_tilt_capped(void)
{
    float thrust[4];
    mixer_allocate(10.0f, (vec3){0, 0, 0}, 0.01f, thrust);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 10.0f / TILT_COS_MIN, thrust[0] + thrust[1] + thrust[2] + thrust[3]);
}

void test_mixer_clamps_and_reports(void)
{
    float thrust[4];

    TEST_ASSERT_EQUAL_INT(1, mixer_allocate(100.0f, (vec3){0, 0, 0}, 1.0f, thrust));
    for(int i = 0; i < 4; i++) TEST_ASSERT_EQUAL_FLOAT(FT_MAX, thrust[i]);

    TEST_ASSERT_EQUAL_INT(1, mixer_allocate(-5.0f, (vec3){0, 0, 0}, 1.0f, thrust));
    for(int i = 0; i < 4; i++) TEST_ASSERT_EQUAL_FLOAT(0.0f, thrust[i]);
}

void test_mixer_thrust_to_speed(void)
{
    const float thrust[4] = {0.0f, THRUST_COEFF * 400.0f * 400.0f, -1.0f, 1.0f};
    float speed[4];
    mixer_thrust_to_speed(thrust, speed);

    TEST_ASSERT_EQUAL_FLOAT(0.0f, speed[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 400.0f, speed[1]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, speed[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, sqrtf(1.0f / THRUST_COEFF), speed[3]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_mixer_hover_splits_evenly);
    RUN_TEST(test_mixer_round_trip);
    RUN_TEST(test_mixer_positive_yaw_raises_motors_2_and_4);
    RUN_TEST(test_mixer_tilt_raises_total_thrust);
    RUN_TEST(test_mixer_tilt_capped);
    RUN_TEST(test_mixer_clamps_and_reports);
    RUN_TEST(test_mixer_thrust_to_speed);
    return UNITY_END();
}
