#ifndef CONTROL_PARAMS_H
#define CONTROL_PARAMS_H

//Placeholder airframe values: replace with measured ones before flight

#define DRONE_MASS          1.0f      //[kg]
#define DRONE_INERTIA_XX    0.010f    //[kg m^2]
#define DRONE_INERTIA_YY    0.010f    //[kg m^2]
#define DRONE_INERTIA_ZZ    0.020f    //[kg m^2]
#define ARM_L1              0.08f     //[m] moment arm for Tx
#define ARM_L2              0.08f     //[m] moment arm for Ty
#define DRAG_THRUST_RATIO   0.016f    //[m] c = kd / kt
#define THRUST_COEFF        1.0e-5f   //[N s^2/rad^2] kt
#define FT_MAX              8.0f      //[N] per motor

#define TILT_COS_MIN        0.5f      //F = Fz / cos(tilt) is capped at 60 degrees tilt

//Altitude: [1/s], outputs a vertical speed setpoint
#define KP_ALT              1.5f
#define VZ_MIN             -1.0f      //[m/s]
#define VZ_MAX              1.5f      //[m/s]

//Vertical speed PID, in [m/s^2] per [m/s]
#define KP_VZ               4.0f
#define KI_VZ               2.0f
#define KD_VZ               0.0f
#define I_LIMIT_VZ         15.0f      //[m/s^2], must exceed g: the integrator carries the hover thrust
#define HOVER_PRELOAD       0.8f      //integrator preload while disarmed, fraction of g

//Attitude: [1/s], outputs an angular rate setpoint
#define KP_ATT_X            6.0f
#define KP_ATT_Y            6.0f
#define KP_ATT_Z            3.0f

//Rate PID, in [rad/s^2] per [rad/s]
#define KP_RATE_X          20.0f
#define KI_RATE_X           5.0f
#define KD_RATE_X           0.05f
#define KP_RATE_Y          20.0f
#define KI_RATE_Y           5.0f
#define KD_RATE_Y           0.05f
#define KP_RATE_Z          10.0f
#define KI_RATE_Z           2.0f
#define KD_RATE_Z           0.0f
#define I_LIMIT_RATE       20.0f      //[rad/s^2]

#define D_FILTER_ALPHA      0.2f      //weight of the newest derivative sample, 1 = unfiltered

#endif
