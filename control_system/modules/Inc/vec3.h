#ifndef VEC3_H
#define VEC3_H

typedef struct{
    float x;
    float y;
    float z;
} vec3;

vec3 vec3_cross(vec3 a, vec3 b);
vec3 vec3_scale(vec3 a, float scalar);
vec3 vec3_sum(vec3 a, vec3 b);
vec3 vec3_subtract(vec3 a, vec3 b);
float vec3_length(vec3 v);
vec3 vec3_normalize(vec3 v);               //the zero vector is returned unchanged

#endif
