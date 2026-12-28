#ifndef SENSORS_H
#define SENSORS_H

#include "imu_types.h"
#include "vec3.h"

//Interface: each build links exactly one implementation (sensors_icm.c, a test fake, ...)

int sensors_init(void);

//Copies up to max_samples, oldest first. Returns the number written, 0 if there are no new samples.
int sensors_read_imu(ImuSample_t *out, int max_samples);

//Return 1 and write the value if a new reading is available, else 0
int sensors_read_gps(vec3 *position, vec3 *velocity);   //one fix, world frame [m], [m/s]
int sensors_read_mag(vec3 *field);      //body frame, any unit
int sensors_read_baro(float *altitude); //world z [m], relative to the start altitude

#endif
