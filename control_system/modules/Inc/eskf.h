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

//IMU noise densities (sigma). White noise from the ICM-42670-P datasheet, bias walk is a guess.
#define SIGMA_ACCEL       9.81e-4f  //[m/s^2/sqrt(Hz)]
#define SIGMA_GYRO        1.2e-4f   //[rad/s/sqrt(Hz)]
#define SIGMA_BIAS_ACCEL  1e-4f     //[m/s^3/sqrt(Hz)]
#define SIGMA_BIAS_GYRO   1e-5f     //[rad/s^2/sqrt(Hz)]

#define SIGMA_GPS_POS_X 0.5f        //[m]
#define SIGMA_GPS_POS_Y 0.5f
#define SIGMA_GPS_POS_Z 2.0f

#define SIGMA_BARO 0.5f             //[m]

//Far above the sensor noise (~0.04): the board is never truly static
#define SIGMA_ACCEL_CORR 5.0f       //[m/s^2]
//Skip the accel update when | |z - b_a| - g | exceeds this: the drone is accelerating
#define ACCEL_GATE 0.25f            //[m/s^2]
#define ACCEL_UPDATE_EVERY_N_SAMPLES 20   //80 Hz at 1.6 kHz

//Earth field direction in ENU (Belgium: inclination ~66 deg, declination ignored)
#define MAG_FIELD_N ((vec3){0.0f, 0.407f, -0.914f})
#define SIGMA_MAG 0.05f             //of the normalized direction
#define MAG_MIN_LENGTH 1e-6f

#define ESKF_M_MAX 3                //largest measurement vector (GPS)

//Initial sigma of the error state. Must not be 0, or every measurement is ignored.
#define SIGMA_INIT_POS        10.0f   //[m]
#define SIGMA_INIT_VEL        1.0f    //[m/s]
#define SIGMA_INIT_THETA      0.1f    //[rad]
#define SIGMA_INIT_BIAS_GYRO  0.01f   //[rad/s]
#define SIGMA_INIT_BIAS_ACCEL 0.1f    //[m/s^2]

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
int eskf_update_accelerometer(EskState_t *state, mat *P, vec3 accel_measured);

int eskf_update_gps(EskState_t *state, mat *P, vec3 measured_position);

//altitude: world z [m], same origin as the filter
int eskf_update_baro(EskState_t *state, mat *P, float altitude);

//Only the direction of mag_measured is used. Returns -1 for a ~zero reading.
int eskf_update_mag(EskState_t *state, mat *P, vec3 mag_measured);

#endif
