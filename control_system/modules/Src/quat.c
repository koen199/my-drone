#include "quat.h"
#include <math.h>

float quat_norm(quat q)
{
    return sqrtf(
        q.w * q.w
        + q.u.x * q.u.x
        + q.u.y * q.u.y
        + q.u.z * q.u.z
    );
}

quat quat_scale(quat q, float scale)
{
    quat scaled = {
        .w = q.w * scale,
        .u = vec3_scale(q.u, scale)
    };
    return scaled;
}

quat quat_normalize(quat q)
{
    float norm = quat_norm(q);
    return quat_scale(q, 1.0f / norm);
}

quat quat_conjugate(quat q)
{
    quat result = {
        .w = q.w,
        .u = vec3_scale(q.u, -1.0f)
    };
    return result;
}

quat quat_from_axis_angle(vec3 axis_angle)
{
    float angle = vec3_length(axis_angle);

    //Small angle: the axis is undefined, use the first-order approximation
    if(angle < 1e-4f){
        quat result = {
            .w = 1.0f,
            .u = vec3_scale(axis_angle, 0.5f)
        };
        return quat_normalize(result);
    }

    vec3 axis = vec3_scale(axis_angle, 1.0f / angle);
    quat result = {
        .w = cosf(angle / 2.0f),
        .u = vec3_scale(axis, sinf(angle / 2.0f))
    };
    return result;
}

//w = wa*wb - dot(ua, ub),  u = wa*ub + wb*ua + cross(ua, ub)
quat quat_multiply(quat a, quat b)
{
    float dot = a.u.x * b.u.x + a.u.y * b.u.y + a.u.z * b.u.z;

    quat result = {
        .w = a.w * b.w - dot,
        .u = vec3_sum(
            vec3_sum(vec3_scale(b.u, a.w), vec3_scale(a.u, b.w)),
            vec3_cross(a.u, b.u)
        )
    };
    return result;
}

int quat_to_rotation_matrix(quat q, mat *R)
{
    if(R->rows != 3 || R->cols != 3) return -1;

    const float w = q.w;
    const float x = q.u.x;
    const float y = q.u.y;
    const float z = q.u.z;

    float *d = R->data;
    d[0] = 1.0f - 2.0f*(y*y + z*z);  d[1] = 2.0f*(x*y - w*z);         d[2] = 2.0f*(x*z + w*y);
    d[3] = 2.0f*(x*y + w*z);         d[4] = 1.0f - 2.0f*(x*x + z*z);  d[5] = 2.0f*(y*z - w*x);
    d[6] = 2.0f*(x*z - w*y);         d[7] = 2.0f*(y*z + w*x);         d[8] = 1.0f - 2.0f*(x*x + y*y);
    return 0;
}

//t = 2 cross(u, v),  v' = v + w t + cross(u, t)
vec3 quat_rotate_vector(vec3 v, quat q)
{
    vec3 t = vec3_scale(vec3_cross(q.u, v), 2);
    vec3 rotated = vec3_sum(
        vec3_sum(v, vec3_scale(t, q.w)),
        vec3_cross(q.u, t)
    );
    return rotated;
}
