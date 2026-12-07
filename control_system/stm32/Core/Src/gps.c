#include "gps.h"

int gps_fetch(float *position, float *velocity){
    //FIXME temp implementation
    for(int i = 0; i < 3; i++){
        position[i] = 0.0f;
        velocity[i] = 0.0f;
    }
    return 0;
}
