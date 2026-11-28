#ifndef MIXER_H
#define MIXER_H

#include "vec3.h"

//Fz: world vertical force [N], T: body torque [N m], cos_tilt = cos(roll) cos(pitch).
//thrust[i] is motor i+1 [N], clamped to [0, FT_MAX]. Returns 1 if any motor was clamped, else 0.
int mixer_allocate(float Fz, vec3 T, float cos_tilt, float thrust[4]);

//Inverse of mixer_allocate before clamping: u = [F, Tx, Ty, Tz]
void mixer_forces_to_wrench(const float thrust[4], float *F, vec3 *T);

//[rad/s]
void mixer_thrust_to_speed(const float thrust[4], float speed[4]);

#endif
