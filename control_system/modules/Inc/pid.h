#ifndef PID_H
#define PID_H

#include <stdint.h>

//The integral is stored already multiplied by ki, so it is in output units and can be preloaded directly
typedef struct{
    float kp;
    float ki;
    float kd;
    float i_limit;
    float d_alpha;
    float integral;
    float prev_measurement;
    float d_filtered;
    uint8_t primed;
} Pid_t;

//d_alpha in (0, 1]: weight of the newest derivative sample
void pid_init(Pid_t *pid, float kp, float ki, float kd, float i_limit, float d_alpha);

//integral is clamped to +-i_limit
void pid_reset(Pid_t *pid, float integral);

//The D term acts on the measurement, so a setpoint step gives no kick
float pid_update(Pid_t *pid, float setpoint, float measurement, float dt);

#endif
