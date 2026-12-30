#include "unity.h"
#include "control_task.h"
#include "control_params.h"
#include "constants.h"
#include "mixer.h"
#include <math.h>

#define DT_US 1000
#define DT    (DT_US * 1e-6f)

typedef struct{
    vec3 position;
    vec3 speed;
    quat orientation;
    vec3 omega;
    uint32_t time_us;
} Body_t;

static Body_t body;

void setUp(void)
{
    control_task_init();
    const Body_t start = {.orientation = {.w = 1.0f}};
    body = start;
}

void tearDown(void) {}

//Rigid body without gyroscopic terms, on flat ground at z = 0
static void step_body(const float thrust[4])
{
    float F;
    vec3 T;
    mixer_forces_to_wrench(thrust, &F, &T);

    const vec3 accel = vec3_sum(
        quat_rotate_vector((vec3){0, 0, F / DRONE_MASS}, body.orientation),
        (vec3){0, 0, -GRAVITY_MAGNITUDE});
    body.speed = vec3_sum(body.speed, vec3_scale(accel, DT));
    body.position = vec3_sum(body.position, vec3_scale(body.speed, DT));
    if(body.position.z <= 0.0f && body.speed.z <= 0.0f){
        body.position.z = 0.0f;
        body.speed = (vec3){0, 0, 0};
    }

    const vec3 omega_dot = {T.x / DRONE_INERTIA_XX, T.y / DRONE_INERTIA_YY, T.z / DRONE_INERTIA_ZZ};
    body.omega = vec3_sum(body.omega, vec3_scale(omega_dot, DT));
    body.orientation = quat_normalize(quat_multiply(body.orientation,
                                                    quat_from_axis_angle(vec3_scale(body.omega, DT))));
    body.time_us += DT_US;
}

static void fly(float seconds)
{
    const int steps = (int)(seconds / DT);
    for(int i = 0; i < steps; i++){
        const EskState_t state = {
            .position = body.position,
            .speed = body.speed,
            .orientation = body.orientation,
        };
        TEST_ASSERT_EQUAL_INT(0, control_task_run(&state, body.omega, body.time_us));
        step_body(control_task_get_motor_thrusts());
    }
}

static float tilt_cos(void)
{
    const quat q = body.orientation;
    return 1.0f - 2.0f * (q.u.x * q.u.x + q.u.y * q.u.y);
}

void test_control_task_disarmed_outputs_zero(void)
{
    const ControlSetpoint_t sp = {.altitude = 1.0f};
    control_task_set_setpoint(&sp);
    fly(1.0f);

    for(int i = 0; i < 4; i++){
        TEST_ASSERT_EQUAL_FLOAT(0.0f, control_task_get_motor_thrusts()[i]);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, control_task_get_motor_speeds()[i]);
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, body.position.z);
}

void test_control_task_armed_at_zero_setpoint_stays_on_ground(void)
{
    control_task_arm(1);
    fly(1.0f);

    TEST_ASSERT_EQUAL_FLOAT(0.0f, body.position.z);
}

void test_control_task_takeoff_and_hover(void)
{
    const ControlSetpoint_t sp = {.altitude = 1.0f};
    control_task_set_setpoint(&sp);
    control_task_arm(1);
    fly(10.0f);

    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, body.position.z);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, body.speed.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, tilt_cos());

    const float *thrust = control_task_get_motor_thrusts();
    TEST_ASSERT_FLOAT_WITHIN(0.05f, DRONE_MASS * GRAVITY_MAGNITUDE,
                             thrust[0] + thrust[1] + thrust[2] + thrust[3]);
}

void test_control_task_levels_after_disturbance(void)
{
    const ControlSetpoint_t sp = {.altitude = 1.0f};
    control_task_set_setpoint(&sp);
    control_task_arm(1);
    fly(5.0f);

    body.orientation = quat_from_axis_angle((vec3){0.3f, -0.2f, 0.0f});
    body.omega = (vec3){1.0f, 0.5f, -1.0f};
    fly(3.0f);

    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, tilt_cos());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, vec3_length(body.omega));
}

void test_control_task_reaches_attitude_setpoint(void)
{
    const ControlSetpoint_t sp = {.altitude = 1.0f, .roll = 0.1f, .yaw = 0.5f};
    control_task_set_setpoint(&sp);
    control_task_arm(1);
    fly(4.0f);

    const quat q = body.orientation;
    const float w = q.w, x = q.u.x, y = q.u.y, z = q.u.z;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.1f, atan2f(2*(w*x + y*z), 1 - 2*(x*x + y*y)));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, asinf(2*(w*y - z*x)));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, atan2f(2*(w*z + x*y), 1 - 2*(y*y + z*z)));
}

void test_control_task_same_time_keeps_outputs(void)
{
    const ControlSetpoint_t sp = {.altitude = 1.0f};
    control_task_set_setpoint(&sp);
    control_task_arm(1);
    fly(0.1f);

    float before[4];
    for(int i = 0; i < 4; i++) before[i] = control_task_get_motor_thrusts()[i];

    // A very different state at an unchanged time must not change anything
    const EskState_t state = {.position = {0, 0, 50.0f}, .orientation = {.w = 1.0f}};
    control_task_run(&state, (vec3){0, 0, 0}, body.time_us - DT_US);

    for(int i = 0; i < 4; i++) TEST_ASSERT_EQUAL_FLOAT(before[i], control_task_get_motor_thrusts()[i]);
}

void test_control_task_disarm_cuts_thrust(void)
{
    const ControlSetpoint_t sp = {.altitude = 1.0f};
    control_task_set_setpoint(&sp);
    control_task_arm(1);
    fly(2.0f);
    control_task_arm(0);

    for(int i = 0; i < 4; i++) TEST_ASSERT_EQUAL_FLOAT(0.0f, control_task_get_motor_thrusts()[i]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_control_task_disarmed_outputs_zero);
    RUN_TEST(test_control_task_armed_at_zero_setpoint_stays_on_ground);
    RUN_TEST(test_control_task_takeoff_and_hover);
    RUN_TEST(test_control_task_levels_after_disturbance);
    RUN_TEST(test_control_task_reaches_attitude_setpoint);
    RUN_TEST(test_control_task_same_time_keeps_outputs);
    RUN_TEST(test_control_task_disarm_cuts_thrust);
    return UNITY_END();
}
