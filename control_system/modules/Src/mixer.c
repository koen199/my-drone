#include <math.h>
#include "mixer.h"
#include "control_params.h"

int mixer_allocate(float Fz, vec3 T, float cos_tilt, float thrust[4])
{
    if(cos_tilt < TILT_COS_MIN) cos_tilt = TILT_COS_MIN;
    const float F = Fz / cos_tilt;

    //The rows of the allocation matrix are orthogonal, so its inverse is A^T scaled per row
    const float x = T.x / ARM_L1;
    const float y = T.y / ARM_L2;
    const float z = T.z / DRAG_THRUST_RATIO;
    thrust[0] = 0.25f * (F - x - y - z);
    thrust[1] = 0.25f * (F - x + y + z);
    thrust[2] = 0.25f * (F + x + y - z);
    thrust[3] = 0.25f * (F + x - y + z);

    int saturated = 0;
    for(int i = 0; i < 4; i++){
        if(thrust[i] < 0.0f){
            thrust[i] = 0.0f;
            saturated = 1;
        }else if(thrust[i] > FT_MAX){
            thrust[i] = FT_MAX;
            saturated = 1;
        }
    }
    return saturated;
}

void mixer_forces_to_wrench(const float thrust[4], float *F, vec3 *T)
{
    const float f1 = thrust[0], f2 = thrust[1], f3 = thrust[2], f4 = thrust[3];
    *F = f1 + f2 + f3 + f4;
    T->x = ARM_L1 * (f3 + f4 - f1 - f2);
    T->y = ARM_L2 * (f2 + f3 - f1 - f4);
    T->z = DRAG_THRUST_RATIO * (f2 + f4 - f1 - f3);
}

void mixer_thrust_to_speed(const float thrust[4], float speed[4])
{
    for(int i = 0; i < 4; i++){
        speed[i] = thrust[i] > 0.0f ? sqrtf(thrust[i] / THRUST_COEFF) : 0.0f;
    }
}
