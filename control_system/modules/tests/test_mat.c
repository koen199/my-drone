#include "unity.h"
#include "mat.h"

void setUp(void) {}
void tearDown(void) {}

void test_mat_mul_2x3_times_3x2(void)
{
    float A_data[2*3] = {1, 2, 3,
                         4, 5, 6};
    float B_data[3*2] = { 7,  8,
                          9, 10,
                         11, 12};
    mat A = {.rows = 2, .cols = 3, .data = A_data};
    mat B = {.rows = 3, .cols = 2, .data = B_data};
    MAT_DECLARE(C, 2, 2);

    const float expected[2*2] = { 58,  64,
                                 139, 154};

    TEST_ASSERT_EQUAL_INT(0, mat_mul(&A, &B, &C));
    TEST_ASSERT_EQUAL_FLOAT_ARRAY(expected, C.data, 2*2);
}

void test_mat_mul_wrong_size(void)
{
    //A is 2x3, so B must have 3 rows: a 2x2 B is a size mismatch
    float A_data[2*3] = {0};
    float B_data[2*2] = {0};
    mat A = {.rows = 2, .cols = 3, .data = A_data};
    mat B = {.rows = 2, .cols = 2, .data = B_data};
    MAT_DECLARE(C, 2, 2);

    TEST_ASSERT_EQUAL_INT(-1, mat_mul(&A, &B, &C));
}

void test_mat_mul_identity(void)
{
    float I_data[2*2] = {1, 0,
                         0, 1};
    float A_data[2*2] = {3, -1,
                         2,  5};
    mat I = {.rows = 2, .cols = 2, .data = I_data};
    mat A = {.rows = 2, .cols = 2, .data = A_data};
    MAT_DECLARE(C, 2, 2);

    TEST_ASSERT_EQUAL_INT(0, mat_mul(&I, &A, &C));
    TEST_ASSERT_EQUAL_FLOAT_ARRAY(A.data, C.data, 2*2);
}

void test_mat_congruence_2x3(void)
{
    //Non-square A: C = A * X * A^T is 2x2 while X is 3x3
    float A_data[2*3] = {1, 2, 3,
                         4, 5, 6};
    float X_data[3*3] = {2, 1, 0,
                         1, 3, 1,
                         0, 1, 4};   //symmetric
    mat A = {.rows = 2, .cols = 3, .data = A_data};
    mat X = {.rows = 3, .cols = 3, .data = X_data};
    MAT_DECLARE(C, 2, 2);

    //A * X = | 4  10 14 |   then  (A * X) * A^T = |  66 150 |
    //        | 13 25 29 |                         | 150 351 |
    const float expected[2*2] = { 66, 150,
                                 150, 351};

    TEST_ASSERT_EQUAL_INT(0, mat_congruence(&A, &X, &C));
    TEST_ASSERT_EQUAL_FLOAT_ARRAY(expected, C.data, 2*2);
}

void test_mat_congruence_identity(void)
{
    //I * X * I^T == X
    float I_data[3*3] = {1, 0, 0,
                         0, 1, 0,
                         0, 0, 1};
    float X_data[3*3] = {2, 1, 0,
                         1, 3, 1,
                         0, 1, 4};
    mat I = {.rows = 3, .cols = 3, .data = I_data};
    mat X = {.rows = 3, .cols = 3, .data = X_data};
    MAT_DECLARE(C, 3, 3);

    TEST_ASSERT_EQUAL_INT(0, mat_congruence(&I, &X, &C));
    TEST_ASSERT_EQUAL_FLOAT_ARRAY(X_data, C.data, 3*3);
}

void test_mat_congruence_in_place(void)
{
    //Like the ESKF predict step: P = F * P * F^T, with the result written over P
    //F is a small "position += velocity * dt" style matrix (identity + 0.1 above the diagonal)
    float F_data[3*3] = {1, 0.1f, 0,
                         0, 1,    0.1f,
                         0, 0,    1};
    float P_data[3*3] = {2, 1, 0,
                         1, 3, 1,
                         0, 1, 4};
    mat F = {.rows = 3, .cols = 3, .data = F_data};
    mat P = {.rows = 3, .cols = 3, .data = P_data};

    //F * P     = | 2.1  1.3  0.1 |      F * P * F^T = | 2.23  1.31  0.1 |
    //            | 1    3.1  1.4 |                    | 1.31  3.24  1.4 |
    //            | 0    1    4   |                    | 0.1   1.4   4   |
    const float expected[3*3] = {2.23f, 1.31f, 0.1f,
                                 1.31f, 3.24f, 1.4f,
                                 0.1f,  1.4f,  4.0f};

    TEST_ASSERT_EQUAL_INT(0, mat_congruence(&F, &P, &P));
    for(int i = 0; i < 3*3; i++){
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected[i], P_data[i]);
    }
}

void test_mat_congruence_exactly_symmetric(void)
{
    //Values that give float rounding: C(i, j) and C(j, i) must still be bit-for-bit equal
    float A_data[3*3] = { 0.3f, -1.7f,  2.9f,
                          1.1f,  0.6f, -0.4f,
                         -2.2f,  0.8f,  1.3f};
    float X_data[3*3] = { 1.7f,  0.2f, -0.3f,
                          0.2f,  2.1f,  0.5f,
                         -0.3f,  0.5f,  0.9f};
    mat A = {.rows = 3, .cols = 3, .data = A_data};
    mat X = {.rows = 3, .cols = 3, .data = X_data};
    MAT_DECLARE(C, 3, 3);

    TEST_ASSERT_EQUAL_INT(0, mat_congruence(&A, &X, &C));
    for(int i = 0; i < 3; i++){
        for(int j = 0; j < 3; j++){
            //== on purpose, not FLOAT_WITHIN: the mirror must make them identical
            TEST_ASSERT_TRUE(MAT_AT(&C, i, j) == MAT_AT(&C, j, i));
        }
    }
}

void test_mat_congruence_wrong_size(void)
{
    float A_data[2*3] = {0};
    float X_data[2*2] = {0};
    mat A = {.rows = 2, .cols = 3, .data = A_data};
    mat X = {.rows = 2, .cols = 2, .data = X_data};   //must be 3x3 (A->cols x A->cols)
    MAT_DECLARE(C, 2, 2);

    TEST_ASSERT_EQUAL_INT(-1, mat_congruence(&A, &X, &C));
}

void test_mat_congruence_output_is_A(void)
{
    //C may not be A: A is still read in step 2 while C is being written
    float A_data[2*2] = {1, 2,
                         3, 4};
    float X_data[2*2] = {1, 0,
                         0, 1};
    mat A = {.rows = 2, .cols = 2, .data = A_data};
    mat X = {.rows = 2, .cols = 2, .data = X_data};

    TEST_ASSERT_EQUAL_INT(-1, mat_congruence(&A, &X, &A));
}

void test_mat_solve_3x3_known_solution(void)
{
    //Pick X_true, compute B = A * X_true, then solve A * X = B: X must come back as X_true
    float A_data[3*3] = {4, 1, 2,
                         1, 5, 3,
                         2, 3, 6};   //symmetric positive definite, like a covariance S
    float A_copy[3*3];
    for(int i = 0; i < 3*3; i++) A_copy[i] = A_data[i];
    float X_true_data[3*2] = { 1, -2,
                               0.5f, 3,
                              -1,  4};
    mat A      = {.rows = 3, .cols = 3, .data = A_data};
    mat X_true = {.rows = 3, .cols = 2, .data = X_true_data};
    MAT_DECLARE(B, 3, 2);
    MAT_DECLARE(X, 3, 2);

    TEST_ASSERT_EQUAL_INT(0, mat_mul(&A, &X_true, &B));
    TEST_ASSERT_EQUAL_INT(0, mat_solve(&A, &B, &X));
    for(int i = 0; i < 3*2; i++){
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, X_true_data[i], X.data[i]);
    }
    //A must not be modified (the elimination works on a copy)
    TEST_ASSERT_EQUAL_FLOAT_ARRAY(A_copy, A_data, 3*3);
}

void test_mat_solve_needs_row_swap(void)
{
    //A(0, 0) == 0: without pivoting this would divide by zero
    //A * (1, 2, 3)^T = (0+4+3, 1+2+3, 2+2+0) = (7, 6, 4)
    float A_data[3*3] = {0, 2, 1,
                         1, 1, 1,
                         2, 1, 0};
    float B_data[3*1] = {7, 6, 4};
    mat A = {.rows = 3, .cols = 3, .data = A_data};
    mat B = {.rows = 3, .cols = 1, .data = B_data};
    MAT_DECLARE(X, 3, 1);

    const float expected[3] = {1, 2, 3};

    TEST_ASSERT_EQUAL_INT(0, mat_solve(&A, &B, &X));
    for(int i = 0; i < 3; i++){
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected[i], X.data[i]);
    }
}

void test_mat_solve_in_place(void)
{
    //X may be the same matrix as B: the result overwrites B
    //| 2 1 | * (1, 3)^T = (5, 10)
    //| 1 3 |
    float A_data[2*2] = {2, 1,
                         1, 3};
    float B_data[2*1] = {5, 10};
    mat A = {.rows = 2, .cols = 2, .data = A_data};
    mat B = {.rows = 2, .cols = 1, .data = B_data};

    TEST_ASSERT_EQUAL_INT(0, mat_solve(&A, &B, &B));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, B_data[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.0f, B_data[1]);
}

void test_mat_solve_kalman_shape(void)
{
    //Same shapes as the GPS update: S is 3x3, B = H * P is 3x15 (k > n)
    //Check the residual: S * X must give back B
    float S_data[3*3] = {2.5f, 0.3f, 0.1f,
                         0.3f, 1.8f, 0.2f,
                         0.1f, 0.2f, 3.1f};
    mat S = {.rows = 3, .cols = 3, .data = S_data};
    MAT_DECLARE(B, 3, 15);
    MAT_DECLARE(X, 3, 15);
    MAT_DECLARE(SX, 3, 15);
    for(int i = 0; i < 3; i++){
        for(int j = 0; j < 15; j++){
            MAT_AT(&B, i, j) = 0.1f * (float)(i + 1) * (float)(j - 7);
        }
    }

    TEST_ASSERT_EQUAL_INT(0, mat_solve(&S, &B, &X));
    TEST_ASSERT_EQUAL_INT(0, mat_mul(&S, &X, &SX));
    for(int i = 0; i < 3*15; i++){
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, B.data[i], SX.data[i]);
    }
}

void test_mat_solve_singular(void)
{
    //Second row is 2x the first: no unique solution
    float A_data[2*2] = {1, 2,
                         2, 4};
    float B_data[2*1] = {1, 2};
    mat A = {.rows = 2, .cols = 2, .data = A_data};
    mat B = {.rows = 2, .cols = 1, .data = B_data};
    MAT_DECLARE(X, 2, 1);

    TEST_ASSERT_EQUAL_INT(-1, mat_solve(&A, &B, &X));
}

void test_mat_solve_wrong_size(void)
{
    float A_data[2*3] = {0};
    float A2_data[2*2] = {1, 0,
                          0, 1};
    float B_data[3*1] = {0};
    mat A_not_square = {.rows = 2, .cols = 3, .data = A_data};
    mat A  = {.rows = 2, .cols = 2, .data = A2_data};
    mat B3 = {.rows = 3, .cols = 1, .data = B_data};   //wrong: needs 2 rows
    mat B2 = {.rows = 2, .cols = 1, .data = B_data};
    MAT_DECLARE(X, 2, 1);
    MAT_DECLARE(X_wrong, 2, 2);                       //wrong: must be 2x1 like B

    TEST_ASSERT_EQUAL_INT(-1, mat_solve(&A_not_square, &B2, &X));
    TEST_ASSERT_EQUAL_INT(-1, mat_solve(&A, &B3, &X));
    TEST_ASSERT_EQUAL_INT(-1, mat_solve(&A, &B2, &X_wrong));
}

void test_mat_solve_output_is_A(void)
{
    float A_data[2*2] = {1, 0,
                         0, 1};
    mat A = {.rows = 2, .cols = 2, .data = A_data};

    TEST_ASSERT_EQUAL_INT(-1, mat_solve(&A, &A, &A));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_mat_mul_2x3_times_3x2);
    RUN_TEST(test_mat_mul_wrong_size);
    RUN_TEST(test_mat_mul_identity);
    RUN_TEST(test_mat_congruence_2x3);
    RUN_TEST(test_mat_congruence_identity);
    RUN_TEST(test_mat_congruence_in_place);
    RUN_TEST(test_mat_congruence_exactly_symmetric);
    RUN_TEST(test_mat_congruence_wrong_size);
    RUN_TEST(test_mat_congruence_output_is_A);
    RUN_TEST(test_mat_solve_3x3_known_solution);
    RUN_TEST(test_mat_solve_needs_row_swap);
    RUN_TEST(test_mat_solve_in_place);
    RUN_TEST(test_mat_solve_kalman_shape);
    RUN_TEST(test_mat_solve_singular);
    RUN_TEST(test_mat_solve_wrong_size);
    RUN_TEST(test_mat_solve_output_is_A);
    return UNITY_END();
}
