#include "vec3.h"
#include <math.h>

vec3 vec3_cross(vec3 a, vec3 b){
    vec3 c;
    c.x = a.y * b.z - a.z * b.y;
    c.y = a.z * b.x - a.x * b.z;
    c.z = a.x * b.y - a.y * b.x;
    return c;
}

vec3 vec3_scale(vec3 a, float scalar)
{
    vec3 b;
    b.x = scalar * a.x;
    b.y = scalar * a.y;
    b.z = scalar * a.z;
    return b;
}

vec3 vec3_sum(vec3 a, vec3 b)
{
    vec3 c;
    c.x = a.x + b.x;
    c.y = a.y + b.y;
    c.z = a.z + b.z;
    return c;
}

vec3 vec3_subtract(vec3 a, vec3 b)
{
    return vec3_sum(a, vec3_scale(b, -1.0f));
}

float vec3_length(vec3 v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

vec3 vec3_normalize(vec3 v)
{
    const float len = vec3_length(v);
    if(len == 0.0f) return v;
    return vec3_scale(v, 1.0f / len);
}
