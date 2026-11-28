#ifndef IMU_TYPES_H
#define IMU_TYPES_H

#include <stdint.h>
#include "vec3.h"

typedef struct{
    vec3 accel;         //[m/s^2], body frame, bias included
    vec3 gyro;          //[rad/s], body frame, bias included
    float temperature;  //[degC]
    uint16_t timestamp; //[us], wraps every 65.536 ms
} ImuSample_t;

#endif
