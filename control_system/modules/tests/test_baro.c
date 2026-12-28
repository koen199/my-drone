#include "unity.h"
#include "baro.h"

void setUp(void) {}
void tearDown(void) {}

void test_baro_zero_at_reference(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, baro_altitude(98765.0f, 98765.0f, 20.0f));
}

//Standard atmosphere: 1013.25 hPa and 15 degC at sea level
void test_baro_standard_atmosphere(void)
{
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 10.0f, baro_altitude(101204.9f, 101325.0f, 15.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 100.0f, baro_altitude(100129.4f, 101325.0f, 15.0f));
}

void test_baro_negative_below_reference(void)
{
    TEST_ASSERT_FLOAT_WITHIN(0.02f, -10.0f, baro_altitude(101445.2f, 101325.0f, 15.0f));
}

void test_baro_warm_air_gives_larger_height(void)
{
    const float cold = baro_altitude(100000.0f, 101325.0f, 0.0f);
    const float warm = baro_altitude(100000.0f, 101325.0f, 27.315f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.1f, warm / cold);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_baro_zero_at_reference);
    RUN_TEST(test_baro_standard_atmosphere);
    RUN_TEST(test_baro_negative_below_reference);
    RUN_TEST(test_baro_warm_air_gives_larger_height);
    return UNITY_END();
}
