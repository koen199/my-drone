#include "unity.h"
#include "pid.h"

void setUp(void) {}
void tearDown(void) {}

void test_pid_proportional_only(void)
{
    Pid_t pid;
    pid_init(&pid, 2.0f, 0.0f, 0.0f, 10.0f, 1.0f);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, pid_update(&pid, 2.0f, 0.5f, 0.01f));
}

void test_pid_integral_accumulates(void)
{
    Pid_t pid;
    pid_init(&pid, 0.0f, 4.0f, 0.0f, 10.0f, 1.0f);

    float out = 0.0f;
    for(int i = 0; i < 100; i++) out = pid_update(&pid, 1.0f, 0.5f, 0.01f);

    // 4 * 0.5 * 1 s
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, out);
}

void test_pid_integral_clamped(void)
{
    Pid_t pid;
    pid_init(&pid, 0.0f, 100.0f, 0.0f, 3.0f, 1.0f);

    float out = 0.0f;
    for(int i = 0; i < 100; i++) out = pid_update(&pid, 1.0f, 0.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, out);

    for(int i = 0; i < 100; i++) out = pid_update(&pid, -1.0f, 0.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -3.0f, out);
}

void test_pid_reset_preloads_integral(void)
{
    Pid_t pid;
    pid_init(&pid, 0.0f, 1.0f, 0.0f, 10.0f, 1.0f);
    pid_reset(&pid, 7.85f);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 7.85f, pid_update(&pid, 0.0f, 0.0f, 0.01f));
}

void test_pid_reset_clamps_preload(void)
{
    Pid_t pid;
    pid_init(&pid, 0.0f, 1.0f, 0.0f, 5.0f, 1.0f);
    pid_reset(&pid, 9.0f);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, pid_update(&pid, 0.0f, 0.0f, 0.01f));
}

void test_pid_derivative_on_measurement(void)
{
    Pid_t pid;
    pid_init(&pid, 0.0f, 0.0f, 0.5f, 10.0f, 1.0f);

    // First call has no previous measurement: no D
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid_update(&pid, 0.0f, 1.0f, 0.01f));
    // Measurement rises 0.1 in 0.01 s: d(error)/dt = -10
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f, pid_update(&pid, 0.0f, 1.1f, 0.01f));
}

void test_pid_no_derivative_kick_on_setpoint_step(void)
{
    Pid_t pid;
    pid_init(&pid, 0.0f, 0.0f, 1.0f, 10.0f, 1.0f);

    pid_update(&pid, 0.0f, 1.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid_update(&pid, 100.0f, 1.0f, 0.01f));
}

void test_pid_derivative_filtered(void)
{
    Pid_t pid;
    pid_init(&pid, 0.0f, 0.0f, 1.0f, 10.0f, 0.25f);

    pid_update(&pid, 0.0f, 0.0f, 0.01f);
    // Raw derivative -10, first filtered step takes a quarter of it
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -2.5f, pid_update(&pid, 0.0f, 0.1f, 0.01f));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_pid_proportional_only);
    RUN_TEST(test_pid_integral_accumulates);
    RUN_TEST(test_pid_integral_clamped);
    RUN_TEST(test_pid_reset_preloads_integral);
    RUN_TEST(test_pid_reset_clamps_preload);
    RUN_TEST(test_pid_derivative_on_measurement);
    RUN_TEST(test_pid_no_derivative_kick_on_setpoint_step);
    RUN_TEST(test_pid_derivative_filtered);
    return UNITY_END();
}
