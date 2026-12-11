//GENERATED from params.toml by simulator/params.py: do not edit, edit params.toml.
//CMake regenerates it on every build where params.toml changed.
#ifndef PARAMS_H
#define PARAMS_H

//vec3 values need vec3.h where they are used
#define PARAMS_HASH "8cd2e3bf83acae8e"

//[physics]
#define GRAVITY_MAGNITUDE 9.81f
#define MAG_FIELD_N ((vec3){0.0f, 0.407f, (-0.914f)})

//[timing]
#define IMU_PERIOD_US 625

//[vehicle]
#define DRONE_MASS 1.0f
#define DRONE_INERTIA_XX 0.01f
#define DRONE_INERTIA_YY 0.01f
#define DRONE_INERTIA_ZZ 0.02f
#define ARM_L1 0.08f
#define ARM_L2 0.08f
#define DRAG_THRUST_RATIO 0.016f
#define THRUST_COEFF 1e-05f
#define FT_MAX 8.0f

//[control]
#define TILT_COS_MIN 0.5f
#define KP_ALT 1.5f
#define VZ_MIN (-1.0f)
#define VZ_MAX 1.5f
#define KP_VZ 4.0f
#define KI_VZ 2.0f
#define KD_VZ 0.0f
#define I_LIMIT_VZ 15.0f
#define HOVER_PRELOAD 0.8f
#define KP_ATT_X 6.0f
#define KP_ATT_Y 6.0f
#define KP_ATT_Z 3.0f
#define KP_RATE_X 20.0f
#define KI_RATE_X 5.0f
#define KD_RATE_X 0.05f
#define KP_RATE_Y 20.0f
#define KI_RATE_Y 5.0f
#define KD_RATE_Y 0.05f
#define KP_RATE_Z 10.0f
#define KI_RATE_Z 2.0f
#define KD_RATE_Z 0.0f
#define I_LIMIT_RATE 20.0f
#define D_FILTER_ALPHA 0.2f

//[eskf]
#define SIGMA_ACCEL 0.000981f
#define SIGMA_GYRO 0.00012f
#define SIGMA_BIAS_ACCEL 0.0001f
#define SIGMA_BIAS_GYRO 1e-05f
#define SIGMA_GPS_POS_X 0.5f
#define SIGMA_GPS_POS_Y 0.5f
#define SIGMA_GPS_POS_Z 2.0f
#define SIGMA_GPS_VEL_XY 0.1f
#define SIGMA_GPS_VEL_Z 0.2f
#define SIGMA_BARO 0.5f
#define SIGMA_ACCEL_CORR_FLIGHT 3.0f
#define ACCEL_GATE 0.2f
#define ACCEL_UPDATE_EVERY_N_SAMPLES 20
#define SIGMA_MAG 0.05f
#define SIGMA_INIT_POS 10.0f
#define SIGMA_INIT_VEL 1.0f
#define SIGMA_INIT_THETA 0.1f
#define SIGMA_INIT_BIAS_GYRO 0.01f
#define SIGMA_INIT_BIAS_ACCEL 0.1f

#endif
