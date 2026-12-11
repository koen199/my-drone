#include "unity.h"
#include "eskf.h"
#include <math.h>
#include <string.h>

void setUp(void) {}
void tearDown(void) {}

static float P_data[ESKF_N * ESKF_N];
static mat P = {.rows = ESKF_N, .cols = ESKF_N, .data = P_data};
static EskState_t state;

static void set_P_diagonal(float d)
{
    mat_initialize_zeros(&P);
    for(int i = 0; i < ESKF_N; i++) MAT_AT(&P, i, i) = d;
}

static void set_H_position(mat *H)
{
    mat_initialize_zeros(H);
    for(int i = 0; i < 3; i++) MAT_AT(H, i, IDX_P + i) = 1.0f;
}

static void assert_state_equal(const EskState_t *expected, const EskState_t *actual)
{
    TEST_ASSERT_EQUAL_MEMORY(expected, actual, sizeof(EskState_t));
}

/* ---------- eskf_init ---------- */

void test_eskf_init_identity_orientation_and_diagonal_P(void)
{
    memset(&state, 0x55, sizeof(state));
    TEST_ASSERT_EQUAL_INT(0, eskf_init(&state, &P));

    TEST_ASSERT_EQUAL_FLOAT(1.0f, state.orientation.w);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.orientation.u.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.position.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.bias_accelerometer.z);

    TEST_ASSERT_EQUAL_FLOAT(SIGMA_INIT_POS * SIGMA_INIT_POS, MAT_AT(&P, IDX_P, IDX_P));
    TEST_ASSERT_EQUAL_FLOAT(SIGMA_INIT_VEL * SIGMA_INIT_VEL, MAT_AT(&P, IDX_V + 1, IDX_V + 1));
    TEST_ASSERT_EQUAL_FLOAT(SIGMA_INIT_THETA * SIGMA_INIT_THETA, MAT_AT(&P, IDX_THETA + 2, IDX_THETA + 2));
    TEST_ASSERT_EQUAL_FLOAT(SIGMA_INIT_BIAS_GYRO * SIGMA_INIT_BIAS_GYRO, MAT_AT(&P, IDX_BG, IDX_BG));
    TEST_ASSERT_EQUAL_FLOAT(SIGMA_INIT_BIAS_ACCEL * SIGMA_INIT_BIAS_ACCEL, MAT_AT(&P, IDX_BA + 2, IDX_BA + 2));
    for(int i = 0; i < ESKF_N; i++){
        for(int j = 0; j < ESKF_N; j++){
            if(i != j) TEST_ASSERT_EQUAL_FLOAT(0.0f, MAT_AT(&P, i, j));
        }
    }
}

/* ---------- eskf_inject_error_state ---------- */

void test_inject_zero_error_changes_nothing(void)
{
    eskf_init(&state, &P);
    state.position = (vec3){1, 2, 3};
    EskState_t before = state;
    const float dx[ESKF_N] = {0};

    eskf_inject_error_state(&state, dx);

    assert_state_equal(&before, &state);
}

void test_inject_adds_vector_parts(void)
{
    eskf_init(&state, &P);
    state.position = (vec3){1, 2, 3};
    state.speed    = (vec3){-1, 0, 1};
    float dx[ESKF_N] = {0};
    dx[IDX_P + 0] = 0.5f;  dx[IDX_P + 2] = -1.0f;
    dx[IDX_V + 1] = 2.0f;
    dx[IDX_BG + 0] = 0.01f;
    dx[IDX_BA + 2] = -0.2f;

    eskf_inject_error_state(&state, dx);

    TEST_ASSERT_EQUAL_FLOAT(1.5f, state.position.x);
    TEST_ASSERT_EQUAL_FLOAT(2.0f, state.position.y);
    TEST_ASSERT_EQUAL_FLOAT(2.0f, state.position.z);
    TEST_ASSERT_EQUAL_FLOAT(2.0f, state.speed.y);
    TEST_ASSERT_EQUAL_FLOAT(0.01f, state.bias_gyro.x);
    TEST_ASSERT_EQUAL_FLOAT(-0.2f, state.bias_accelerometer.z);
}

void test_inject_rotation_composes_quaternion(void)
{
    eskf_init(&state, &P);
    float dx[ESKF_N] = {0};
    dx[IDX_THETA + 2] = 0.1f;

    eskf_inject_error_state(&state, dx);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, cosf(0.05f), state.orientation.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f,        state.orientation.u.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f,        state.orientation.u.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, sinf(0.05f), state.orientation.u.z);

    eskf_inject_error_state(&state, dx);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, cosf(0.1f), state.orientation.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, sinf(0.1f), state.orientation.u.z);
}

/* ---------- eskf_update ---------- */

void test_update_gps_uncorrelated(void)
{
    //K = 4 / (4 + 1) = 0.8 per axis: dp = 0.8 y, P_pos = 0.8, rest unchanged
    eskf_init(&state, &P);
    set_P_diagonal(4.0f);
    MAT_DECLARE(H, 3, ESKF_N);
    set_H_position(&H);
    float R_data[3*3] = {1, 0, 0,
                         0, 1, 0,
                         0, 0, 1};
    mat R = {.rows = 3, .cols = 3, .data = R_data};
    const float y[3] = {1, 2, -1};

    TEST_ASSERT_EQUAL_INT(0, eskf_update(&state, &P, y, &H, &R));

    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  0.8f, state.position.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f,  1.6f, state.position.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.8f, state.position.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.speed.x);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, state.orientation.w);

    for(int i = 0; i < ESKF_N; i++){
        const float expected = (i < IDX_P + 3) ? 0.8f : 4.0f;
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected, MAT_AT(&P, i, i));
    }
}

void test_update_scalar_corrects_correlated_velocity(void)
{
    //P(pos x, vel x) = |4 1; 1 2|, H = [1 0], R = 1, y = 1
    //S = 5, K = (0.8, 0.2), P+ = P - K S K^T = |0.8 0.2; 0.2 1.8|
    eskf_init(&state, &P);
    set_P_diagonal(1.0f);
    MAT_AT(&P, IDX_P, IDX_P) = 4.0f;
    MAT_AT(&P, IDX_V, IDX_V) = 2.0f;
    MAT_AT(&P, IDX_P, IDX_V) = 1.0f;
    MAT_AT(&P, IDX_V, IDX_P) = 1.0f;
    MAT_DECLARE(H, 1, ESKF_N);
    mat_initialize_zeros(&H);
    MAT_AT(&H, 0, IDX_P) = 1.0f;
    float R_data[1] = {1.0f};
    mat R = {.rows = 1, .cols = 1, .data = R_data};
    const float y[1] = {1.0f};

    TEST_ASSERT_EQUAL_INT(0, eskf_update(&state, &P, y, &H, &R));

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.8f, state.position.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, state.speed.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, state.position.y);

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.8f, MAT_AT(&P, IDX_P, IDX_P));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, MAT_AT(&P, IDX_P, IDX_V));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.8f, MAT_AT(&P, IDX_V, IDX_V));
}

void test_update_keeps_P_symmetric_and_reduces_variance(void)
{
    eskf_init(&state, &P);
    MAT_AT(&P, IDX_P + 0, IDX_V + 0) = MAT_AT(&P, IDX_V + 0, IDX_P + 0) = 0.5f;
    MAT_AT(&P, IDX_P + 1, IDX_THETA) = MAT_AT(&P, IDX_THETA, IDX_P + 1) = 0.1f;
    MAT_AT(&P, IDX_P + 2, IDX_BA + 2) = MAT_AT(&P, IDX_BA + 2, IDX_P + 2) = 0.05f;
    float diag_before[ESKF_N];
    for(int i = 0; i < ESKF_N; i++) diag_before[i] = MAT_AT(&P, i, i);

    MAT_DECLARE(H, 3, ESKF_N);
    set_H_position(&H);
    float R_data[3*3] = {0.25f, 0, 0,
                         0, 0.25f, 0,
                         0, 0,     4.0f};
    mat R = {.rows = 3, .cols = 3, .data = R_data};
    const float y[3] = {3.0f, -2.0f, 1.0f};

    TEST_ASSERT_EQUAL_INT(0, eskf_update(&state, &P, y, &H, &R));

    for(int i = 0; i < ESKF_N; i++){
        TEST_ASSERT_TRUE(MAT_AT(&P, i, i) <= diag_before[i] + 1e-6f);
        TEST_ASSERT_TRUE(MAT_AT(&P, i, i) > 0.0f);
        for(int j = 0; j < ESKF_N; j++){
            TEST_ASSERT_TRUE(MAT_AT(&P, i, j) == MAT_AT(&P, j, i));
        }
    }
}

void test_update_singular_S_leaves_state_and_P_untouched(void)
{
    //P = 0 and R = 0 gives S = 0
    eskf_init(&state, &P);
    mat_initialize_zeros(&P);
    state.position = (vec3){1, 2, 3};
    EskState_t before = state;
    MAT_DECLARE(H, 3, ESKF_N);
    set_H_position(&H);
    MAT_DECLARE(R, 3, 3);
    mat_initialize_zeros(&R);
    const float y[3] = {1, 1, 1};

    TEST_ASSERT_EQUAL_INT(-1, eskf_update(&state, &P, y, &H, &R));

    assert_state_equal(&before, &state);
    for(int i = 0; i < ESKF_N * ESKF_N; i++) TEST_ASSERT_EQUAL_FLOAT(0.0f, P_data[i]);
}

void test_update_wrong_sizes(void)
{
    eskf_init(&state, &P);
    EskState_t before = state;
    const float y[ESKF_M_MAX + 1] = {0};

    MAT_DECLARE(H_big, ESKF_M_MAX + 1, ESKF_N);
    mat_initialize_zeros(&H_big);
    MAT_DECLARE(R_big, ESKF_M_MAX + 1, ESKF_M_MAX + 1);
    mat_initialize_identity(&R_big);
    TEST_ASSERT_EQUAL_INT(-1, eskf_update(&state, &P, y, &H_big, &R_big));

    MAT_DECLARE(H, 3, ESKF_N);
    set_H_position(&H);
    MAT_DECLARE(R_wrong, 2, 2);
    mat_initialize_identity(&R_wrong);
    TEST_ASSERT_EQUAL_INT(-1, eskf_update(&state, &P, y, &H, &R_wrong));

    MAT_DECLARE(H_narrow, 3, 3);
    mat_initialize_identity(&H_narrow);
    MAT_DECLARE(R, 3, 3);
    mat_initialize_identity(&R);
    TEST_ASSERT_EQUAL_INT(-1, eskf_update(&state, &P, y, &H_narrow, &R));

    assert_state_equal(&before, &state);
}

/* ---------- eskf_update_accelerometer ---------- */

#define TEST_SIGMA_ACCEL 0.5f

static float rotation_angle(quat q)
{
    return 2.0f * atan2f(vec3_length(q.u), q.w);
}

void test_accel_level_at_rest_changes_nothing(void)
{
    eskf_init(&state, &P);
    const vec3 accel = {0.0f, 0.0f, GRAVITY_MAGNITUDE};

    TEST_ASSERT_EQUAL_INT(0, eskf_update_accelerometer(&state, &P, accel, TEST_SIGMA_ACCEL));

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, state.orientation.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, vec3_length(state.orientation.u));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, vec3_length(state.bias_accelerometer));
    const float theta_var = SIGMA_INIT_THETA * SIGMA_INIT_THETA;
    TEST_ASSERT_TRUE(MAT_AT(&P, IDX_THETA + 0, IDX_THETA + 0) < theta_var);
    TEST_ASSERT_TRUE(MAT_AT(&P, IDX_THETA + 1, IDX_THETA + 1) < theta_var);
}

void test_accel_corrects_tilt(void)
{
    //Board level, estimate tilted: also catches a wrong sign in H (tilt would grow)
    eskf_init(&state, &P);
    state.orientation = quat_from_axis_angle((vec3){0.05f, 0.0f, 0.0f});
    const float tilt_before = rotation_angle(state.orientation);
    const vec3 accel = {0.0f, 0.0f, GRAVITY_MAGNITUDE};

    TEST_ASSERT_EQUAL_INT(0, eskf_update_accelerometer(&state, &P, accel, TEST_SIGMA_ACCEL));

    const float tilt_after = rotation_angle(state.orientation);
    TEST_ASSERT_TRUE(tilt_after < 0.8f * tilt_before);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, state.orientation.u.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, state.orientation.u.z);
}

void test_accel_cannot_see_yaw(void)
{
    eskf_init(&state, &P);
    state.orientation = quat_from_axis_angle((vec3){0.0f, 0.0f, 0.3f});
    const quat before = state.orientation;
    const vec3 accel = {0.0f, 0.0f, GRAVITY_MAGNITUDE};

    TEST_ASSERT_EQUAL_INT(0, eskf_update_accelerometer(&state, &P, accel, TEST_SIGMA_ACCEL));

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, before.w,   state.orientation.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, before.u.z, state.orientation.u.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, SIGMA_INIT_THETA * SIGMA_INIT_THETA,
                             MAT_AT(&P, IDX_THETA + 2, IDX_THETA + 2));
}

void test_accel_gated_when_accelerating(void)
{
    eskf_init(&state, &P);
    state.orientation = quat_from_axis_angle((vec3){0.05f, 0.0f, 0.0f});
    EskState_t before = state;
    float P_before[ESKF_N * ESKF_N];
    memcpy(P_before, P_data, sizeof(P_before));
    const vec3 accel = {0.0f, 0.0f, 12.0f};

    TEST_ASSERT_EQUAL_INT(1, eskf_update_accelerometer(&state, &P, accel, TEST_SIGMA_ACCEL));

    assert_state_equal(&before, &state);
    TEST_ASSERT_EQUAL_MEMORY(P_before, P_data, sizeof(P_before));
}

/* ---------- eskf_update_mag ---------- */

void test_mag_matching_reading_changes_nothing(void)
{
    //Scaled: only the direction may matter
    eskf_init(&state, &P);
    const vec3 mag = vec3_scale(MAG_FIELD_N, 48.0f);

    TEST_ASSERT_EQUAL_INT(0, eskf_update_mag(&state, &P, mag));

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, state.orientation.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, vec3_length(state.orientation.u));
    TEST_ASSERT_TRUE(MAT_AT(&P, IDX_THETA + 2, IDX_THETA + 2) < SIGMA_INIT_THETA * SIGMA_INIT_THETA);
}

void test_mag_corrects_yaw(void)
{
    //Accel updates first: without a certain roll/pitch the filter blames pitch, not yaw
    eskf_init(&state, &P);
    for(int k = 0; k < 10; k++){
        eskf_update_accelerometer(&state, &P, (vec3){0.0f, 0.0f, GRAVITY_MAGNITUDE}, TEST_SIGMA_ACCEL);
    }
    const float true_yaw = 0.3f;
    const vec3 mag = quat_rotate_vector(MAG_FIELD_N, quat_from_axis_angle((vec3){0, 0, -true_yaw}));

    TEST_ASSERT_EQUAL_INT(0, eskf_update_mag(&state, &P, mag));

    const float yaw = 2.0f * atan2f(state.orientation.u.z, state.orientation.w);
    TEST_ASSERT_TRUE(yaw > 0.05f);
    TEST_ASSERT_TRUE(yaw < true_yaw);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, state.orientation.u.x);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, state.orientation.u.y);
}

void test_mag_zero_reading_rejected(void)
{
    eskf_init(&state, &P);
    EskState_t before = state;
    float P_before[ESKF_N * ESKF_N];
    memcpy(P_before, P_data, sizeof(P_before));

    TEST_ASSERT_EQUAL_INT(-1, eskf_update_mag(&state, &P, (vec3){0, 0, 0}));

    assert_state_equal(&before, &state);
    TEST_ASSERT_EQUAL_MEMORY(P_before, P_data, sizeof(P_before));
}

/* ---------- eskf_construct_mat_F / eskf_construct_mat_Q ---------- */

void test_F_blocks_level_orientation(void)
{
    const float dt = 0.01f;
    const float g = GRAVITY_MAGNITUDE;
    const quat q = {.w = 1.0f, .u = {0, 0, 0}};
    static float F_data[ESKF_N * ESKF_N];
    mat F = {.rows = ESKF_N, .cols = ESKF_N, .data = F_data};

    TEST_ASSERT_EQUAL_INT(0, eskf_construct_mat_F((vec3){0, 0, g}, (vec3){0, 0, 0.2f}, q, dt, &F));

    for(int i = 0; i < 3; i++){
        TEST_ASSERT_FLOAT_WITHIN(1e-7f, dt,  MAT_AT(&F, IDX_P + i, IDX_V + i));
        TEST_ASSERT_FLOAT_WITHIN(1e-7f, -dt, MAT_AT(&F, IDX_THETA + i, IDX_BG + i));
        TEST_ASSERT_FLOAT_WITHIN(1e-7f, -dt, MAT_AT(&F, IDX_V + i, IDX_BA + i));
        TEST_ASSERT_FLOAT_WITHIN(1e-7f, 1.0f, MAT_AT(&F, IDX_THETA + i, IDX_THETA + i));
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f,  g * dt, MAT_AT(&F, IDX_V + 0, IDX_THETA + 1));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -g * dt, MAT_AT(&F, IDX_V + 1, IDX_THETA + 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f,    MAT_AT(&F, IDX_V + 2, IDX_THETA + 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-7f,  0.2f * dt, MAT_AT(&F, IDX_THETA + 0, IDX_THETA + 1));
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, -0.2f * dt, MAT_AT(&F, IDX_THETA + 1, IDX_THETA + 0));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, MAT_AT(&F, IDX_P, IDX_THETA));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, MAT_AT(&F, IDX_P, IDX_BA));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, MAT_AT(&F, IDX_BG, IDX_V));
}

void test_Q_diagonal_values(void)
{
    const float dt = 0.01f;
    static float Q_data[ESKF_N * ESKF_N];
    mat Q = {.rows = ESKF_N, .cols = ESKF_N, .data = Q_data};

    TEST_ASSERT_EQUAL_INT(0, eskf_construct_mat_Q(dt, &Q));

    for(int i = 0; i < 3; i++){
        TEST_ASSERT_EQUAL_FLOAT(0.0f, MAT_AT(&Q, IDX_P + i, IDX_P + i));
        TEST_ASSERT_EQUAL_FLOAT(SIGMA_ACCEL * SIGMA_ACCEL * dt, MAT_AT(&Q, IDX_V + i, IDX_V + i));
        TEST_ASSERT_EQUAL_FLOAT(SIGMA_GYRO * SIGMA_GYRO * dt, MAT_AT(&Q, IDX_THETA + i, IDX_THETA + i));
        TEST_ASSERT_EQUAL_FLOAT(SIGMA_BIAS_GYRO * SIGMA_BIAS_GYRO * dt, MAT_AT(&Q, IDX_BG + i, IDX_BG + i));
        TEST_ASSERT_EQUAL_FLOAT(SIGMA_BIAS_ACCEL * SIGMA_BIAS_ACCEL * dt, MAT_AT(&Q, IDX_BA + i, IDX_BA + i));
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, MAT_AT(&Q, IDX_V, IDX_THETA));
}

/* ---------- eskf_predict ---------- */

void test_predict_level_at_rest_stays_put(void)
{
    eskf_init(&state, &P);
    for(int k = 0; k < 100; k++){
        TEST_ASSERT_EQUAL_INT(0, eskf_predict(&state, &P, (vec3){0, 0, GRAVITY_MAGNITUDE}, (vec3){0, 0, 0}, 0.01f));
    }

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, vec3_length(state.position));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, vec3_length(state.speed));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, state.orientation.w);
}

void test_predict_free_fall(void)
{
    //v_z = -g n dt = -0.981,  p_z = -g dt^2 (0 + ... + n-1) = -0.044145
    eskf_init(&state, &P);
    for(int k = 0; k < 10; k++){
        eskf_predict(&state, &P, (vec3){0, 0, 0}, (vec3){0, 0, 0}, 0.01f);
    }

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.981f,    state.speed.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.044145f, state.position.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, state.position.x);
}

void test_predict_constant_yaw_rate(void)
{
    eskf_init(&state, &P);
    for(int k = 0; k < 100; k++){
        eskf_predict(&state, &P, (vec3){0, 0, GRAVITY_MAGNITUDE}, (vec3){0, 0, 1.0f}, 0.01f);
    }

    TEST_ASSERT_FLOAT_WITHIN(1e-4f, cosf(0.5f), state.orientation.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, sinf(0.5f), state.orientation.u.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, vec3_length(state.speed));
}

void test_predict_subtracts_gyro_bias(void)
{
    eskf_init(&state, &P);
    state.bias_gyro = (vec3){0, 0, 0.1f};
    for(int k = 0; k < 100; k++){
        eskf_predict(&state, &P, (vec3){0, 0, GRAVITY_MAGNITUDE}, (vec3){0, 0, 0.1f}, 0.01f);
    }

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, state.orientation.w);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, vec3_length(state.orientation.u));
}

void test_predict_grows_uncertainty_and_keeps_P_symmetric(void)
{
    eskf_init(&state, &P);
    float diag_before[ESKF_N];
    for(int i = 0; i < ESKF_N; i++) diag_before[i] = MAT_AT(&P, i, i);

    for(int k = 0; k < 50; k++){
        eskf_predict(&state, &P, (vec3){0.3f, -0.2f, GRAVITY_MAGNITUDE}, (vec3){0.1f, 0.05f, -0.2f}, 0.01f);
    }

    TEST_ASSERT_TRUE(MAT_AT(&P, IDX_P, IDX_P) > diag_before[IDX_P]);
    for(int i = 0; i < ESKF_N; i++){
        TEST_ASSERT_TRUE(MAT_AT(&P, i, i) >= diag_before[i]);
        for(int j = 0; j < ESKF_N; j++){
            TEST_ASSERT_TRUE(MAT_AT(&P, i, j) == MAT_AT(&P, j, i));
        }
    }
}

void test_predict_F_uses_orientation_before_the_step(void)
{
    //P(v, ba_x) = -R(q)[:, x] dt. With q at 90 deg yaw, body x = world y.
    //Using the orientation after the step (147 deg) would give -0.054 / +0.084.
    const float dt = 0.1f;
    eskf_init(&state, &P);
    mat_initialize_zeros(&P);
    MAT_AT(&P, IDX_BA, IDX_BA) = 1.0f;
    state.orientation = quat_from_axis_angle((vec3){0, 0, PI / 2.0f});

    TEST_ASSERT_EQUAL_INT(0, eskf_predict(&state, &P, (vec3){0, 0, GRAVITY_MAGNITUDE}, (vec3){0, 0, 10.0f}, dt));

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -dt,  MAT_AT(&P, IDX_V + 1, IDX_BA));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, MAT_AT(&P, IDX_V + 0, IDX_BA));
}

void test_predict_wrong_P_size(void)
{
    eskf_init(&state, &P);
    EskState_t before = state;
    MAT_DECLARE(P_small, 3, 3);

    TEST_ASSERT_EQUAL_INT(-1, eskf_predict(&state, &P_small, (vec3){0, 0, 0}, (vec3){0, 0, 0}, 0.01f));
    assert_state_equal(&before, &state);
}

/* ---------- eskf_update_gps ---------- */

void test_update_gps_uses_gps_noise(void)
{
    //K_x = K_y = 4 / (4 + 0.25),  K_z = 4 / (4 + 4) = 0.5
    eskf_init(&state, &P);
    set_P_diagonal(4.0f);

    TEST_ASSERT_EQUAL_INT(0, eskf_update_gps(&state, &P, (vec3){1, 2, -1}));

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f / 4.25f * 1.0f, state.position.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f / 4.25f * 2.0f, state.position.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f,               state.position.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.speed.x);
}

/* ---------- eskf_update_gps_velocity ---------- */

void test_update_gps_velocity_uses_gps_velocity_noise(void)
{
    //K_xy = 4 / (4 + 0.1^2),  K_z = 4 / (4 + 0.2^2)
    eskf_init(&state, &P);
    set_P_diagonal(4.0f);

    TEST_ASSERT_EQUAL_INT(0, eskf_update_gps_velocity(&state, &P, (vec3){1, 2, -1}));

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f / 4.01f * 1.0f,  state.speed.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f / 4.01f * 2.0f,  state.speed.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -4.0f / 4.04f,        state.speed.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.position.x);
}

void test_gps_velocity_corrects_tilt(void)
{
    //Board level and hovering, estimate rolled: the wrong tilt makes the predicted velocity drift
    //by g * dtheta * t, and the velocity-tilt covariance from F maps the GPS residual back onto the tilt
    eskf_init(&state, &P);
    state.orientation = quat_from_axis_angle((vec3){0.05f, 0.0f, 0.0f});
    const float tilt_before = rotation_angle(state.orientation);
    const vec3 accel = {0.0f, 0.0f, GRAVITY_MAGNITUDE};

    for(int k = 0; k < 200; k++){
        TEST_ASSERT_EQUAL_INT(0, eskf_predict(&state, &P, accel, (vec3){0, 0, 0}, 0.01f));
    }
    TEST_ASSERT_TRUE(fabsf(state.speed.y) > 0.5f);

    TEST_ASSERT_EQUAL_INT(0, eskf_update_gps_velocity(&state, &P, (vec3){0, 0, 0}));

    const float tilt_after = rotation_angle(state.orientation);
    TEST_ASSERT_TRUE(tilt_after < 0.5f * tilt_before);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, state.orientation.u.z);
}

/* ---------- eskf_update_baro ---------- */

void test_baro_only_moves_height(void)
{
    //K = 4 / (4 + 0.25)
    eskf_init(&state, &P);
    set_P_diagonal(4.0f);

    TEST_ASSERT_EQUAL_INT(0, eskf_update_baro(&state, &P, 5.0f));

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f / 4.25f * 5.0f, state.position.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.position.x);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.position.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f * 0.25f / 4.25f, MAT_AT(&P, IDX_P + 2, IDX_P + 2));
    TEST_ASSERT_EQUAL_FLOAT(4.0f, MAT_AT(&P, IDX_P, IDX_P));
}

void test_baro_corrects_correlated_vertical_speed(void)
{
    //K_vz = P(vz, pz) / (P(pz, pz) + R) = 2 / 4.25
    eskf_init(&state, &P);
    set_P_diagonal(4.0f);
    MAT_AT(&P, IDX_P + 2, IDX_V + 2) = 2.0f;
    MAT_AT(&P, IDX_V + 2, IDX_P + 2) = 2.0f;

    TEST_ASSERT_EQUAL_INT(0, eskf_update_baro(&state, &P, 5.0f));

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f / 4.25f * 5.0f, state.speed.z);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, state.speed.x);
}

void test_baro_matching_reading_changes_nothing(void)
{
    eskf_init(&state, &P);
    state.position.z = 3.0f;
    EskState_t before = state;

    TEST_ASSERT_EQUAL_INT(0, eskf_update_baro(&state, &P, 3.0f));

    assert_state_equal(&before, &state);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_F_blocks_level_orientation);
    RUN_TEST(test_Q_diagonal_values);
    RUN_TEST(test_predict_level_at_rest_stays_put);
    RUN_TEST(test_predict_free_fall);
    RUN_TEST(test_predict_constant_yaw_rate);
    RUN_TEST(test_predict_subtracts_gyro_bias);
    RUN_TEST(test_predict_grows_uncertainty_and_keeps_P_symmetric);
    RUN_TEST(test_predict_F_uses_orientation_before_the_step);
    RUN_TEST(test_predict_wrong_P_size);
    RUN_TEST(test_update_gps_uses_gps_noise);
    RUN_TEST(test_update_gps_velocity_uses_gps_velocity_noise);
    RUN_TEST(test_gps_velocity_corrects_tilt);
    RUN_TEST(test_eskf_init_identity_orientation_and_diagonal_P);
    RUN_TEST(test_inject_zero_error_changes_nothing);
    RUN_TEST(test_inject_adds_vector_parts);
    RUN_TEST(test_inject_rotation_composes_quaternion);
    RUN_TEST(test_update_gps_uncorrelated);
    RUN_TEST(test_update_scalar_corrects_correlated_velocity);
    RUN_TEST(test_update_keeps_P_symmetric_and_reduces_variance);
    RUN_TEST(test_update_singular_S_leaves_state_and_P_untouched);
    RUN_TEST(test_update_wrong_sizes);
    RUN_TEST(test_accel_level_at_rest_changes_nothing);
    RUN_TEST(test_accel_corrects_tilt);
    RUN_TEST(test_accel_cannot_see_yaw);
    RUN_TEST(test_accel_gated_when_accelerating);
    RUN_TEST(test_mag_matching_reading_changes_nothing);
    RUN_TEST(test_mag_corrects_yaw);
    RUN_TEST(test_mag_zero_reading_rejected);
    RUN_TEST(test_baro_only_moves_height);
    RUN_TEST(test_baro_corrects_correlated_vertical_speed);
    RUN_TEST(test_baro_matching_reading_changes_nothing);
    return UNITY_END();
}
