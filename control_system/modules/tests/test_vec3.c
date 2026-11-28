#include "unity.h"
#include "vec3.h"

void setUp(void) {}
void tearDown(void) {}

void test_vec3_cross_perpendicular(void)
{
    const vec3 a = {1,0,0};
    const vec3 b = {0,1,0};

    vec3 c = vec3_cross(a, b); 

    TEST_ASSERT_EQUAL_FLOAT(0, c.x);
    TEST_ASSERT_EQUAL_FLOAT(0, c.y);
    TEST_ASSERT_EQUAL_FLOAT(1, c.z);
}

void test_vec3_cross_parallel(void)
{
    const vec3 a = {1,0,0};
    const vec3 b = {1,0,0};

    vec3 c = vec3_cross(a, b); 

    TEST_ASSERT_EQUAL_FLOAT(0, c.x);
    TEST_ASSERT_EQUAL_FLOAT(0, c.y);
    TEST_ASSERT_EQUAL_FLOAT(0, c.z);
}

void test_vec3_scale(void)
{
    const vec3 a = {1, -2, 3};

    vec3 b = vec3_scale(a, 2.5f);

    TEST_ASSERT_EQUAL_FLOAT(2.5f, b.x);
    TEST_ASSERT_EQUAL_FLOAT(-5.0f, b.y);
    TEST_ASSERT_EQUAL_FLOAT(7.5f, b.z);
}

void test_vec3_sum(void)
{
    const vec3 a = {1, 2, 3};
    const vec3 b = {4, 5, 6};

    vec3 c = vec3_sum(a, b);

    TEST_ASSERT_EQUAL_FLOAT(5, c.x);
    TEST_ASSERT_EQUAL_FLOAT(7, c.y);
    TEST_ASSERT_EQUAL_FLOAT(9, c.z);
}

void test_vec3_length(void)
{
    const vec3 v = {3, -4, 12};   // 9 + 16 + 144 = 169 -> 13

    TEST_ASSERT_EQUAL_FLOAT(13, vec3_length(v));
}

void test_vec3_length_zero(void)
{
    const vec3 v = {0, 0, 0};

    TEST_ASSERT_EQUAL_FLOAT(0, vec3_length(v));
}

void test_vec3_normalize(void)
{
    const vec3 v = {3, -4, 12};   //length 13

    vec3 u = vec3_normalize(v);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f / 13.0f, u.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -4.0f / 13.0f, u.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 12.0f / 13.0f, u.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, vec3_length(u));
}

void test_vec3_normalize_zero_stays_zero(void)
{
    //No division by 0: the result must be 0, not NaN
    vec3 u = vec3_normalize((vec3){0, 0, 0});

    TEST_ASSERT_EQUAL_FLOAT(0, u.x);
    TEST_ASSERT_EQUAL_FLOAT(0, u.y);
    TEST_ASSERT_EQUAL_FLOAT(0, u.z);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_vec3_normalize);
    RUN_TEST(test_vec3_normalize_zero_stays_zero);
    RUN_TEST(test_vec3_cross_perpendicular);
    RUN_TEST(test_vec3_cross_parallel);
    RUN_TEST(test_vec3_scale);
    RUN_TEST(test_vec3_sum);
    RUN_TEST(test_vec3_length);
    RUN_TEST(test_vec3_length_zero);
    return UNITY_END();
}
