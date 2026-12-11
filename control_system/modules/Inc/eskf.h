#ifndef ESKF_H
#define ESKF_H

#include "vec3.h"
#include "quat.h"
#include "mat.h"
#include "constants.h"

//World frame is ENU. The accelerometer reads +g up at rest, so adding this cancels gravity.
#define GRAVITY_VECTOR ((vec3){0.0f, 0.0f, -GRAVITY_MAGNITUDE})

//Error state dx = [dp, dv, dtheta, dbg, dba]: start index of each 3-element block
#define ESKF_N        15
#define IDX_P         0
#define IDX_V         3
#define IDX_THETA     6
#define IDX_BG        9
#define IDX_BA        12

//Noise, gates and initial sigmas: [eskf] in params.toml. MAG_FIELD_N: [physics].
#include "params.h"

#define MAG_MIN_LENGTH 1e-6f
#define ESKF_M_MAX 3                //largest measurement vector (GPS)

typedef struct{
    vec3 position;
    vec3 speed;
    quat orientation;
    vec3 bias_gyro;
    vec3 bias_accelerometer;
} EskState_t;

int eskf_init(EskState_t *state, mat *P);

//accel_measured, gyro_measured: raw IMU readings (body frame, bias included)
int eskf_predict(EskState_t *state, mat *P, vec3 accel_measured, vec3 gyro_measured, float dt);

//accel, omega: bias-corrected. F and Q must be 15x15.
int eskf_construct_mat_F(vec3 accel, vec3 omega, quat q, float dt, mat *F);
int eskf_construct_mat_Q(float dt, mat *Q);

//y: residual (m elements), H: m x 15, R: m x m, m <= ESKF_M_MAX.
//Returns -1 on a size mismatch or singular S; state and P are then untouched.
int eskf_update(EskState_t *state, mat *P, const float *y, const mat *H, const mat *R);

void eskf_inject_error_state(EskState_t *state, const float *dx);

//Returns 1 when skipped by ACCEL_GATE. Cannot observe yaw.
int eskf_update_accelerometer(EskState_t *state, mat *P, vec3 accel_measured, float sigma);

int eskf_update_gps(EskState_t *state, mat *P, vec3 measured_position);

//World frame [m/s]. Also corrects roll/pitch: a tilt error makes the predicted velocity drift by g * dtheta * t.
int eskf_update_gps_velocity(EskState_t *state, mat *P, vec3 measured_velocity);

//altitude: world z [m], same origin as the filter
int eskf_update_baro(EskState_t *state, mat *P, float altitude);

//Only the direction of mag_measured is used. Returns -1 for a ~zero reading.
int eskf_update_mag(EskState_t *state, mat *P, vec3 mag_measured);

#endif
