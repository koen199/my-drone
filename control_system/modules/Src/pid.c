#include "pid.h"

static float clamp(float x, float limit)
{
    if(x > limit) return limit;
    if(x < -limit) return -limit;
    return x;
}

void pid_init(Pid_t *pid, float kp, float ki, float kd, float i_limit, float d_alpha)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->i_limit = i_limit;
    pid->d_alpha = d_alpha;
    pid_reset(pid, 0.0f);
}

void pid_reset(Pid_t *pid, float integral)
{
    pid->integral = clamp(integral, pid->i_limit);
    pid->prev_measurement = 0.0f;
    pid->d_filtered = 0.0f;
    pid->primed = 0;
}

float pid_update(Pid_t *pid, float setpoint, float measurement, float dt)
{
    const float error = setpoint - measurement;
    pid->integral = clamp(pid->integral + pid->ki * error * dt, pid->i_limit);

    float derivative = 0.0f;
    if(pid->primed && dt > 0.0f){
        const float raw = -(measurement - pid->prev_measurement) / dt;
        pid->d_filtered += pid->d_alpha * (raw - pid->d_filtered);
        derivative = pid->kd * pid->d_filtered;
    }
    pid->prev_measurement = measurement;
    pid->primed = 1;

    return pid->kp * error + pid->integral + derivative;
}
