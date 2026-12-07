#include "eskf.h"
#include <math.h>

static vec3 dx_block(const float *dx, int idx)
{
    vec3 v = {dx[idx], dx[idx + 1], dx[idx + 2]};
    return v;
}

int eskf_init(EskState_t *state, mat *P)
{
    if(P->rows != ESKF_N || P->cols != ESKF_N) return -1;

    const EskState_t initial = {
        .orientation = {.w = 1.0f, .u = {0.0f, 0.0f, 0.0f}}
    };
    *state = initial;

    mat_initialize_zeros(P);
    for(int i = 0; i < 3; i++){
        MAT_AT(P, IDX_P + i,     IDX_P + i)     = SIGMA_INIT_POS * SIGMA_INIT_POS;
        MAT_AT(P, IDX_V + i,     IDX_V + i)     = SIGMA_INIT_VEL * SIGMA_INIT_VEL;
        MAT_AT(P, IDX_THETA + i, IDX_THETA + i) = SIGMA_INIT_THETA * SIGMA_INIT_THETA;
        MAT_AT(P, IDX_BG + i,    IDX_BG + i)    = SIGMA_INIT_BIAS_GYRO * SIGMA_INIT_BIAS_GYRO;
        MAT_AT(P, IDX_BA + i,    IDX_BA + i)    = SIGMA_INIT_BIAS_ACCEL * SIGMA_INIT_BIAS_ACCEL;
    }
    return 0;
}

void eskf_inject_error_state(EskState_t *state, const float *dx)
{
    state->position           = vec3_sum(state->position,           dx_block(dx, IDX_P));
    state->speed              = vec3_sum(state->speed,              dx_block(dx, IDX_V));
    state->bias_gyro          = vec3_sum(state->bias_gyro,          dx_block(dx, IDX_BG));
    state->bias_accelerometer = vec3_sum(state->bias_accelerometer, dx_block(dx, IDX_BA));

    //Right-multiply: dtheta is a body-frame rotation, same as in predict
    quat dq = quat_from_axis_angle(dx_block(dx, IDX_THETA));
    state->orientation = quat_normalize(quat_multiply(state->orientation, dq));
}

/* ---------- Predict ---------- */

//        dp      dv     dtheta           dbg      dba
//  F = | I       I*dt   0                0        0       |  dp
//      | 0       I      -R[a_b]x*dt      0        -R*dt   |  dv
//      | 0       0      I - [w_b]x*dt    -I*dt    0       |  dtheta
//      | 0       0      0                I        0       |  dbg
//      | 0       0      0                0        I       |  dba
int eskf_construct_mat_F(vec3 accel, vec3 omega, quat q, float dt, mat *F)
{
    if(F->rows != ESKF_N || F->cols != ESKF_N) return -1;

    for(int i = 0; i < ESKF_N * ESKF_N; i++){
        F->data[i] = 0.0f;
    }
    for(int i = 0; i < ESKF_N; i++){
        MAT_AT(F, i, i) = 1.0f;
    }

    MAT_DECLARE(R, 3, 3);
    MAT_DECLARE(A_skew, 3, 3);
    MAT_DECLARE(RA, 3, 3);
    MAT_DECLARE(W_skew, 3, 3);
    quat_to_rotation_matrix(q, &R);
    mat_vector_skew(accel, &A_skew);
    mat_mul(&R, &A_skew, &RA);
    mat_vector_skew(omega, &W_skew);

    for(int i = 0; i < 3; i++){
        MAT_AT(F, IDX_P + i, IDX_V + i) = dt;
        MAT_AT(F, IDX_THETA + i, IDX_BG + i) = -dt;

        for(int j = 0; j < 3; j++){
            MAT_AT(F, IDX_V + i, IDX_THETA + j) = -MAT_AT(&RA, i, j) * dt;
            MAT_AT(F, IDX_V + i, IDX_BA + j)    = -MAT_AT(&R, i, j) * dt;
            MAT_AT(F, IDX_THETA + i, IDX_THETA + j) -= MAT_AT(&W_skew, i, j) * dt;
        }
    }
    return 0;
}

int eskf_construct_mat_Q(float dt, mat *Q)
{
    if(Q->rows != ESKF_N || Q->cols != ESKF_N) return -1;

    for(int i = 0; i < ESKF_N * ESKF_N; i++){
        Q->data[i] = 0.0f;
    }

    const float q_v     = SIGMA_ACCEL * SIGMA_ACCEL * dt;
    const float q_theta = SIGMA_GYRO * SIGMA_GYRO * dt;
    const float q_bg    = SIGMA_BIAS_GYRO * SIGMA_BIAS_GYRO * dt;
    const float q_ba    = SIGMA_BIAS_ACCEL * SIGMA_BIAS_ACCEL * dt;

    //Position block stays 0: no direct noise source
    for(int i = 0; i < 3; i++){
        MAT_AT(Q, IDX_V + i,     IDX_V + i)     = q_v;
        MAT_AT(Q, IDX_THETA + i, IDX_THETA + i) = q_theta;
        MAT_AT(Q, IDX_BG + i,    IDX_BG + i)    = q_bg;
        MAT_AT(Q, IDX_BA + i,    IDX_BA + i)    = q_ba;
    }
    return 0;
}

//P = F P F^T in place. Fixed 15x15 version of mat_congruence; computes the upper
//triangle and mirrors it so P stays exactly symmetric.
static int propagate_covariance(const mat *F, mat *P)
{
    if(F->rows != ESKF_N || F->cols != ESKF_N) return -1;
    if(P->rows != ESKF_N || P->cols != ESKF_N) return -1;
    if(P->data == F->data) return -1;

    const float *f = F->data;
    float *p = P->data;
    static float tmp[ESKF_N * ESKF_N];   //900 bytes: too big for the 1 KB stack

    for(int i = 0; i < ESKF_N; i++){
        for(int j = 0; j < ESKF_N; j++){
            float v = 0.0f;
            for(int k = 0; k < ESKF_N; k++){
                v += f[i * ESKF_N + k] * p[k * ESKF_N + j];
            }
            tmp[i * ESKF_N + j] = v;
        }
    }

    for(int i = 0; i < ESKF_N; i++){
        for(int j = i; j < ESKF_N; j++){
            float v = 0.0f;
            for(int k = 0; k < ESKF_N; k++){
                v += tmp[i * ESKF_N + k] * f[j * ESKF_N + k];
            }
            p[i * ESKF_N + j] = v;
            p[j * ESKF_N + i] = v;
        }
    }
    return 0;
}

int eskf_predict(EskState_t *state, mat *P, vec3 accel_measured, vec3 gyro_measured, float dt)
{
    if(P->rows != ESKF_N || P->cols != ESKF_N) return -1;

    static float F_data[ESKF_N * ESKF_N];
    static float Q_data[ESKF_N * ESKF_N];
    mat F = {.rows = ESKF_N, .cols = ESKF_N, .data = F_data};
    mat Q = {.rows = ESKF_N, .cols = ESKF_N, .data = Q_data};

    const vec3 accel = vec3_subtract(accel_measured, state->bias_accelerometer);
    const vec3 omega = vec3_subtract(gyro_measured, state->bias_gyro);

    //Covariance first: F must be evaluated at the orientation before the step
    eskf_construct_mat_F(accel, omega, state->orientation, dt, &F);
    eskf_construct_mat_Q(dt, &Q);
    propagate_covariance(&F, P);
    mat_sum(P, &Q, P);

    state->position = vec3_sum(state->position, vec3_scale(state->speed, dt));

    vec3 accel_n = quat_rotate_vector(accel, state->orientation);
    accel_n = vec3_sum(accel_n, GRAVITY_VECTOR);
    state->speed = vec3_sum(state->speed, vec3_scale(accel_n, dt));

    quat dq = quat_from_axis_angle(vec3_scale(omega, dt));
    state->orientation = quat_normalize(quat_multiply(state->orientation, dq));
    return 0;
}

/* ---------- Update ---------- */

//Joseph form P = (I - K H) P (I - K H)^T + K R K^T: stays symmetric positive definite in float
static void covariance_update_joseph(mat *P, const mat *K, const mat *H, const mat *R)
{
    static float A[ESKF_N * ESKF_N];      //I - K H
    static float T[ESKF_N * ESKF_N];      //A P
    static float KR[ESKF_N * ESKF_M_MAX]; //K R
    const int m = H->rows;
    float *p = P->data;

    for(int i = 0; i < ESKF_N; i++){
        for(int j = 0; j < ESKF_N; j++){
            float v = (i == j) ? 1.0f : 0.0f;
            for(int l = 0; l < m; l++){
                v -= MAT_AT(K, i, l) * MAT_AT(H, l, j);
            }
            A[i * ESKF_N + j] = v;
        }
    }

    for(int i = 0; i < ESKF_N; i++){
        for(int j = 0; j < ESKF_N; j++){
            float v = 0.0f;
            for(int k = 0; k < ESKF_N; k++){
                v += A[i * ESKF_N + k] * p[k * ESKF_N + j];
            }
            T[i * ESKF_N + j] = v;
        }
    }

    for(int i = 0; i < ESKF_N; i++){
        for(int j = 0; j < m; j++){
            float v = 0.0f;
            for(int l = 0; l < m; l++){
                v += MAT_AT(K, i, l) * MAT_AT(R, l, j);
            }
            KR[i * m + j] = v;
        }
    }

    //P = T A^T + KR K^T, upper triangle mirrored
    for(int i = 0; i < ESKF_N; i++){
        for(int j = i; j < ESKF_N; j++){
            float v = 0.0f;
            for(int k = 0; k < ESKF_N; k++){
                v += T[i * ESKF_N + k] * A[j * ESKF_N + k];
            }
            for(int l = 0; l < m; l++){
                v += KR[i * m + l] * MAT_AT(K, j, l);
            }
            p[i * ESKF_N + j] = v;
            p[j * ESKF_N + i] = v;
        }
    }
}

int eskf_update(EskState_t *state, mat *P, const float *y, const mat *H, const mat *R)
{
    const int m = H->rows;
    if(m < 1 || m > ESKF_M_MAX) return -1;
    if(H->cols != ESKF_N) return -1;
    if(R->rows != m || R->cols != m) return -1;
    if(P->rows != ESKF_N || P->cols != ESKF_N) return -1;

    static float HP_data[ESKF_M_MAX * ESKF_N];
    static float Ht_data[ESKF_N * ESKF_M_MAX];
    static float S_data[ESKF_M_MAX * ESKF_M_MAX];
    static float K_data[ESKF_N * ESKF_M_MAX];
    static float dx[ESKF_N];
    mat HP = {.rows = m,      .cols = ESKF_N, .data = HP_data};
    mat Ht = {.rows = ESKF_N, .cols = m,      .data = Ht_data};
    mat S  = {.rows = m,      .cols = m,      .data = S_data};
    mat K  = {.rows = ESKF_N, .cols = m,      .data = K_data};

    //S = H P H^T + R
    mat_mul(H, P, &HP);
    mat_transpose(H, &Ht);
    mat_mul(&HP, &Ht, &S);
    mat_sum(&S, R, &S);

    //K = P H^T S^-1 = (S^-1 H P)^T, since S and P are symmetric
    if(mat_solve(&S, &HP, &HP) != 0) return -1;
    mat_transpose(&HP, &K);

    mat Y  = {.rows = m,      .cols = 1, .data = (float *)y};
    mat DX = {.rows = ESKF_N, .cols = 1, .data = dx};
    mat_mul(&K, &Y, &DX);

    covariance_update_joseph(P, &K, H, R);
    eskf_inject_error_state(state, dx);
    return 0;
}

int eskf_update_accelerometer(EskState_t *state, mat *P, vec3 accel_measured)
{
    const vec3 z_corr = vec3_subtract(accel_measured, state->bias_accelerometer);

    if(fabsf(vec3_length(z_corr) - GRAVITY_MAGNITUDE) > ACCEL_GATE) return 1;

    //a_pred = -R(q)^T g: at rest the accelerometer measures the reaction force, opposite to gravity
    const vec3 a_pred = vec3_scale(
        quat_rotate_vector(GRAVITY_VECTOR, quat_conjugate(state->orientation)),
        -1.0f
    );

    const vec3 r = vec3_subtract(z_corr, a_pred);
    const float residual[3] = {r.x, r.y, r.z};

    MAT_DECLARE(R, 3, 3);
    mat_initialize_zeros(&R);
    for(int i = 0; i < 3; i++){
        MAT_AT(&R, i, i) = SIGMA_ACCEL_CORR * SIGMA_ACCEL_CORR;
    }

    //H = [0 0 [a_pred]x 0 I]
    MAT_DECLARE(H, 3, ESKF_N);
    MAT_DECLARE(A_skew, 3, 3);
    MAT_DECLARE(I3, 3, 3);
    mat_initialize_zeros(&H);
    mat_vector_skew(a_pred, &A_skew);
    mat_initialize_identity(&I3);
    if(mat_set_block(&H, 0, IDX_THETA, &A_skew) != 0) return -1;
    if(mat_set_block(&H, 0, IDX_BA, &I3) != 0) return -1;

    return eskf_update(state, P, residual, &H, &R);
}

int eskf_update_gps(EskState_t *state, mat *P, vec3 measured_position)
{
    const vec3 r = vec3_subtract(measured_position, state->position);
    const float residual[3] = {r.x, r.y, r.z};

    MAT_DECLARE(R, 3, 3);
    mat_initialize_zeros(&R);
    MAT_AT(&R, 0, 0) = SIGMA_GPS_POS_X * SIGMA_GPS_POS_X;
    MAT_AT(&R, 1, 1) = SIGMA_GPS_POS_Y * SIGMA_GPS_POS_Y;
    MAT_AT(&R, 2, 2) = SIGMA_GPS_POS_Z * SIGMA_GPS_POS_Z;

    //H = [I 0 0 0 0]
    MAT_DECLARE(H, 3, ESKF_N);
    MAT_DECLARE(I3, 3, 3);
    mat_initialize_zeros(&H);
    mat_initialize_identity(&I3);
    if(mat_set_block(&H, 0, IDX_P, &I3) != 0) return -1;

    return eskf_update(state, P, residual, &H, &R);
}

int eskf_update_gps_velocity(EskState_t *state, mat *P, vec3 measured_velocity)
{
    const vec3 r = vec3_subtract(measured_velocity, state->speed);
    const float residual[3] = {r.x, r.y, r.z};

    MAT_DECLARE(R, 3, 3);
    mat_initialize_zeros(&R);
    MAT_AT(&R, 0, 0) = SIGMA_GPS_VEL_XY * SIGMA_GPS_VEL_XY;
    MAT_AT(&R, 1, 1) = SIGMA_GPS_VEL_XY * SIGMA_GPS_VEL_XY;
    MAT_AT(&R, 2, 2) = SIGMA_GPS_VEL_Z * SIGMA_GPS_VEL_Z;

    //H = [0 I 0 0 0]: the tilt is corrected through the velocity-tilt covariance P built by F
    MAT_DECLARE(H, 3, ESKF_N);
    MAT_DECLARE(I3, 3, 3);
    mat_initialize_zeros(&H);
    mat_initialize_identity(&I3);
    if(mat_set_block(&H, 0, IDX_V, &I3) != 0) return -1;

    return eskf_update(state, P, residual, &H, &R);
}

int eskf_update_baro(EskState_t *state, mat *P, float altitude)
{
    const float residual[1] = {altitude - state->position.z};

    MAT_DECLARE(R, 1, 1);
    MAT_AT(&R, 0, 0) = SIGMA_BARO * SIGMA_BARO;

    //H = [e3^T 0 0 0 0]
    MAT_DECLARE(H, 1, ESKF_N);
    mat_initialize_zeros(&H);
    MAT_AT(&H, 0, IDX_P + 2) = 1.0f;

    return eskf_update(state, P, residual, &H, &R);
}

int eskf_update_mag(EskState_t *state, mat *P, vec3 mag_measured)
{
    if(vec3_length(mag_measured) < MAG_MIN_LENGTH) return -1;
    const vec3 z = vec3_normalize(mag_measured);

    //m_b = R(q)^T m_n: q rotates body -> world, so world -> body uses the conjugate
    const vec3 m_b = quat_rotate_vector(vec3_normalize(MAG_FIELD_N), quat_conjugate(state->orientation));

    const vec3 r = vec3_subtract(z, m_b);
    const float residual[3] = {r.x, r.y, r.z};

    MAT_DECLARE(R, 3, 3);
    mat_initialize_zeros(&R);
    for(int i = 0; i < 3; i++){
        MAT_AT(&R, i, i) = SIGMA_MAG * SIGMA_MAG;
    }

    //H = [0 0 [m_b]x 0 0]: no magnetometer bias is estimated
    MAT_DECLARE(H, 3, ESKF_N);
    MAT_DECLARE(M_skew, 3, 3);
    mat_initialize_zeros(&H);
    mat_vector_skew(m_b, &M_skew);
    if(mat_set_block(&H, 0, IDX_THETA, &M_skew) != 0) return -1;

    return eskf_update(state, P, residual, &H, &R);
}
