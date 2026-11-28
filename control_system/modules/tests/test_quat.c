#include "unity.h"
#include "quat.h"
#include <math.h>

void setUp(void) {}
void tearDown(void) {}

void test_quat_from_axis_angle_90deg_z(void)
{
    // 90 degrees (pi/2 rad) around Z
    // expected: w = cos(45 deg), u = (0, 0, sin(45 deg))
    const vec3 axis_angle = {0, 0, 1.57079633f};

    quat q = quat_from_axis_angle(axis_angle);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.70710678f, q.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f,        q.u.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f,        q.u.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.70710678f, q.u.z);
}

void test_quat_from_axis_angle_zero(void)
{
    // No rotation (board lying still) must give the identity quaternion, not NaN
    const vec3 axis_angle = {0, 0, 0};

    quat q = quat_from_axis_angle(axis_angle);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, q.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, q.u.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, q.u.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, q.u.z);
}

void test_quat_rotate_vector_90deg_z(void)
{
    // q = 90 degrees around Z: w = cos(45 deg), u = (0, 0, sin(45 deg))
    // Rotating the X axis 90 degrees around Z gives the Y axis
    const quat q = {.w = 0.70710678f, .u = {0, 0, 0.70710678f}};
    const vec3 v = {1, 0, 0};

    vec3 r = quat_rotate_vector(v, q);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, r.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, r.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, r.z);
}

void test_quat_multiply(void)
{
    // (1 + 2i + 3j + 4k) * (5 + 6i + 7j + 8k) = -60 + 12i + 30j + 24k
    const quat a = {.w = 1, .u = {2, 3, 4}};
    const quat b = {.w = 5, .u = {6, 7, 8}};

    quat c = quat_multiply(a, b);

    TEST_ASSERT_EQUAL_FLOAT(-60, c.w);
    TEST_ASSERT_EQUAL_FLOAT(12,  c.u.x);
    TEST_ASSERT_EQUAL_FLOAT(30,  c.u.y);
    TEST_ASSERT_EQUAL_FLOAT(24,  c.u.z);
}

void test_quat_to_rotation_matrix_matches_rotate(void)
{
    //Arbitrary rotation: R(q) * v must give the same result as rotating v with q directly
    const quat q = quat_from_axis_angle((vec3){0.3f, -0.5f, 0.8f});
    vec3 v = {1, 2, 3};
    MAT_DECLARE(R, 3, 3);
    mat v_col = {.rows = 3, .cols = 1, .data = &v.x};  //v as a 3x1 column
    MAT_DECLARE(Rv, 3, 1);

    TEST_ASSERT_EQUAL_INT(0, quat_to_rotation_matrix(q, &R));
    TEST_ASSERT_EQUAL_INT(0, mat_mul(&R, &v_col, &Rv));

    vec3 expected = quat_rotate_vector(v, q);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected.x, Rv.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected.y, Rv.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected.z, Rv.data[2]);
}

void test_quat_conjugate_negates_vector_part(void)
{
    //q* = (w, -u): the scalar part stays, the vector part flips sign
    const quat q = {.w = 1, .u = {2, -3, 4}};

    quat c = quat_conjugate(q);

    TEST_ASSERT_EQUAL_FLOAT( 1, c.w);
    TEST_ASSERT_EQUAL_FLOAT(-2, c.u.x);
    TEST_ASSERT_EQUAL_FLOAT( 3, c.u.y);
    TEST_ASSERT_EQUAL_FLOAT(-4, c.u.z);
}

void test_quat_conjugate_is_inverse_of_unit(void)
{
    //For a unit quaternion q * q* = identity (1, 0, 0, 0): the conjugate is the inverse
    const quat q = quat_from_axis_angle((vec3){0.3f, -0.5f, 0.8f});

    quat r = quat_multiply(q, quat_conjugate(q));

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, r.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, r.u.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, r.u.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, r.u.z);
}

void test_quat_conjugate_undoes_rotation(void)
{
    //Rotating with q and then with q* must give the original vector back
    const quat q = quat_from_axis_angle((vec3){0.3f, -0.5f, 0.8f});
    const vec3 v = {1, 2, 3};

    vec3 back = quat_rotate_vector(quat_rotate_vector(v, q), quat_conjugate(q));

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, v.x, back.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, v.y, back.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, v.z, back.z);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_quat_from_axis_angle_90deg_z);
    RUN_TEST(test_quat_from_axis_angle_zero);
    RUN_TEST(test_quat_rotate_vector_90deg_z);
    RUN_TEST(test_quat_multiply);
    RUN_TEST(test_quat_to_rotation_matrix_matches_rotate);
    RUN_TEST(test_quat_conjugate_negates_vector_part);
    RUN_TEST(test_quat_conjugate_is_inverse_of_unit);
    RUN_TEST(test_quat_conjugate_undoes_rotation);
    return UNITY_END();
}
