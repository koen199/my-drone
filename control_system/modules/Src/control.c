#include <math.h>
#include "control.h"
#include "control_params.h"
#include "mat.h"

float control_altitude(float z_sp, float z_m)
{
    const float vz_sp = KP_ALT * (z_sp - z_m);
    if(vz_sp > VZ_MAX) return VZ_MAX;
    if(vz_sp < VZ_MIN) return VZ_MIN;
    return vz_sp;
}

//R = Rz(yaw) Ry(pitch) Rx(roll)
static void euler_to_rotation_matrix(float roll, float pitch, float yaw, mat *R)
{
    const float cr = cosf(roll),  sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float cy = cosf(yaw),   sy = sinf(yaw);

    float *d = R->data;
    d[0] = cy*cp;  d[1] = cy*sp*sr - sy*cr;  d[2] = cy*sp*cr + sy*sr;
    d[3] = sy*cp;  d[4] = sy*sp*sr + cy*cr;  d[5] = sy*sp*cr - cy*sr;
    d[6] = -sp;    d[7] = cp*sr;             d[8] = cp*cr;
}

int control_attitude(quat q_m, float roll_sp, float pitch_sp, float yaw_sp, vec3 *omega_sp)
{
    MAT_DECLARE(R_m, 3, 3);
    MAT_DECLARE(R_m_T, 3, 3);
    MAT_DECLARE(R_d, 3, 3);
    MAT_DECLARE(R_e, 3, 3);

    quat_to_rotation_matrix(q_m, &R_m);
    euler_to_rotation_matrix(roll_sp, pitch_sp, yaw_sp, &R_d);
    mat_transpose(&R_m, &R_m_T);
    if(mat_mul(&R_m_T, &R_d, &R_e) != 0) return -1;

    //sin(angle) * axis: no singularity at zero error
    const vec3 e_R = {
        0.5f * (MAT_AT(&R_e, 2, 1) - MAT_AT(&R_e, 1, 2)),
        0.5f * (MAT_AT(&R_e, 0, 2) - MAT_AT(&R_e, 2, 0)),
        0.5f * (MAT_AT(&R_e, 1, 0) - MAT_AT(&R_e, 0, 1)),
    };
    omega_sp->x = KP_ATT_X * e_R.x;
    omega_sp->y = KP_ATT_Y * e_R.y;
    omega_sp->z = KP_ATT_Z * e_R.z;
    return 0;
}

vec3 control_rate(Pid_t pid[3], vec3 omega_sp, vec3 omega_m, float dt)
{
    const vec3 T = {
        DRONE_INERTIA_XX * pid_update(&pid[0], omega_sp.x, omega_m.x, dt),
        DRONE_INERTIA_YY * pid_update(&pid[1], omega_sp.y, omega_m.y, dt),
        DRONE_INERTIA_ZZ * pid_update(&pid[2], omega_sp.z, omega_m.z, dt),
    };
    return T;
}

float control_vertical_speed(Pid_t *pid, float vz_sp, float vz_m, float dt)
{
    return DRONE_MASS * pid_update(pid, vz_sp, vz_m, dt);
}
