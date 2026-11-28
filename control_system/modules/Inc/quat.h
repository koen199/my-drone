#ifndef QUAT_H
#define QUAT_H

#include "vec3.h"
#include "mat.h"

//q = w + u, u = (x, y, z)
typedef struct{
    float w;
    vec3 u;
} quat;

float quat_norm(quat q);
quat quat_scale(quat q, float scale);
quat quat_normalize(quat q);                   //q must not be all zeros
quat quat_conjugate(quat q);                   //inverse of a unit quaternion
quat quat_multiply(quat a, quat b);            //Hamilton product
quat quat_from_axis_angle(vec3 axis_angle);    //rotation vector (axis * angle)
vec3 quat_rotate_vector(vec3 v, quat q);       //R(q) * v
int quat_to_rotation_matrix(quat q, mat *R);   //R must be 3x3

#endif
