#include "control_task.h"
#include "control.h"
#include "control_params.h"
#include "constants.h"
#include "mixer.h"
#include "pid.h"

static ControlSetpoint_t setpoint;
static Pid_t pid_rate[3];
static Pid_t pid_vz;
static float thrust[4];
static float speed[4];
static uint8_t armed;
static uint8_t time_valid;   //a flag, because 0 is a valid time
static uint32_t prev_time_us;

static void hold_on_ground(void)
{
    for(int i = 0; i < 3; i++) pid_reset(&pid_rate[i], 0.0f);
    pid_reset(&pid_vz, HOVER_PRELOAD * GRAVITY_MAGNITUDE);
    for(int i = 0; i < 4; i++){
        thrust[i] = 0.0f;
        speed[i] = 0.0f;
    }
}

int control_task_init(void)
{
    const ControlSetpoint_t zero = {0};
    setpoint = zero;
    pid_init(&pid_rate[0], KP_RATE_X, KI_RATE_X, KD_RATE_X, I_LIMIT_RATE, D_FILTER_ALPHA);
    pid_init(&pid_rate[1], KP_RATE_Y, KI_RATE_Y, KD_RATE_Y, I_LIMIT_RATE, D_FILTER_ALPHA);
    pid_init(&pid_rate[2], KP_RATE_Z, KI_RATE_Z, KD_RATE_Z, I_LIMIT_RATE, D_FILTER_ALPHA);
    pid_init(&pid_vz, KP_VZ, KI_VZ, KD_VZ, I_LIMIT_VZ, D_FILTER_ALPHA);
    armed = 0;
    time_valid = 0;
    hold_on_ground();
    return 0;
}

void control_task_set_setpoint(const ControlSetpoint_t *sp)
{
    setpoint = *sp;
}

void control_task_arm(int arm)
{
    armed = arm ? 1 : 0;
    if(!armed) hold_on_ground();
}

//cos(roll) cos(pitch) = R(q)[2][2]
static float cos_tilt(quat q)
{
    return 1.0f - 2.0f * (q.u.x * q.u.x + q.u.y * q.u.y);
}

int control_task_run(const EskState_t *state, vec3 omega_m, uint32_t time_us)
{
    if(time_valid && time_us == prev_time_us) return 0;
    //The uint32_t subtraction keeps dt correct across the wrap
    const float dt = time_valid ? (uint32_t)(time_us - prev_time_us) * 1e-6f : 0.0f;
    prev_time_us = time_us;
    time_valid = 1;

    if(!armed || dt <= 0.0f){
        if(!armed) hold_on_ground();
        return 0;
    }

    const float vz_sp = control_altitude(setpoint.altitude, state->position.z);
    const float Fz = control_vertical_speed(&pid_vz, vz_sp, state->speed.z, dt);

    vec3 omega_sp;
    if(control_attitude(state->orientation, setpoint.roll, setpoint.pitch, setpoint.yaw, &omega_sp) != 0){
        return -1;
    }
    const vec3 T = control_rate(pid_rate, omega_sp, omega_m, dt);

    mixer_allocate(Fz, T, cos_tilt(state->orientation), thrust);
    mixer_thrust_to_speed(thrust, speed);
    return 0;
}

const float *control_task_get_motor_thrusts(void)
{
    return thrust;
}

const float *control_task_get_motor_speeds(void)
{
    return speed;
}
