#include "chassis.h"
#include "robot_def.h"

#include "LK9025.h"
#include "arm_math.h"
#include "can_comm.h"
#include "dji_motor.h"
#include "general_def.h"
#include "ins_task.h"
#include "light_gate.h"
#include "message_center.h"

#include <math.h>
#include <string.h>

#ifndef light_gate_l_Pin
#define light_gate_l_Pin GPIO_PIN_11
#endif

#ifndef light_gate_r_Pin
#define light_gate_r_Pin GPIO_PIN_13
#endif

#ifndef CHASSIS_STEER_COSINE_OPTIMIZATION
#define CHASSIS_STEER_COSINE_OPTIMIZATION 1
#endif

#define CHASSIS_WHEEL_COUNT 2
#define CHASSIS_LEFT 0
#define CHASSIS_RIGHT 1

#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)
#define LEFT_WHEEL_TO_CORE_M ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X) / 1000.0f)
#define RIGHT_WHEEL_TO_CORE_M ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X) / 1000.0f)
#define CHASSIS_ROTATE_WZ_RAD_S (2.0f * PI)
#define CHASSIS_FOLLOW_KP 0.08f
#define CHASSIS_FOLLOW_MAX_WZ_RAD_S (4.0f * PI)
#define STEER_FIND_ZERO_SPEED (-4000.0f)

#define LIGHT_GATE_NO_EDGE 0
#define LIGHT_GATE_BLOCKED_TO_CLEAR 1
#define LIGHT_GATE_CLEAR_TO_BLOCKED 2

typedef struct
{
    LKMotorInstance *motor;
    float target_speed_rad_s;
} ChassisWheelMotor_t;

typedef struct
{
    DJIMotorInstance *motor;
    float zero_angle;
    float target_angle;
    float target_rad;
    float now_total_angle;
    float now_single_angle;
    float now_total_rad;
    float now_single_rad;
    uint8_t find_zero_flag;
    uint8_t zero_edge_type;
} ChassisSteerMotor_t;

#ifdef CHASSIS_BOARD
static CANCommInstance *chassis_can_comm;
static attitude_t *chassis_imu_data;
#endif

#ifdef ONE_BOARD
static Publisher_t *chassis_pub;
static Subscriber_t *chassis_sub;
#endif

static Chassis_Ctrl_Cmd_s chassis_cmd_recv;
static Chassis_Upload_Data_s chassis_feedback_data;

static ChassisWheelMotor_t wheel_motor[CHASSIS_WHEEL_COUNT];
static ChassisSteerMotor_t steer_motor[CHASSIS_WHEEL_COUNT];
static LightGateInstance *light_gate[CHASSIS_WHEEL_COUNT];

static const float wheel_to_core[CHASSIS_WHEEL_COUNT] = {
    LEFT_WHEEL_TO_CORE_M,
    RIGHT_WHEEL_TO_CORE_M,
};
static const float wheel_azimuth[CHASSIS_WHEEL_COUNT] = {
    PI,
    0.0f,
};
static const float light_gate_error[CHASSIS_WHEEL_COUNT][2] = {
    {-4.13f, -4.13f},
    {-4.53f, -4.53f},
};

static float chassis_vx_ref;
static float chassis_vy_ref;
static float chassis_wz_ref;

static Motor_Reverse_Flag_e WheelMotorDirection(uint8_t wheel)
{
    return (wheel == CHASSIS_RIGHT) ? MOTOR_DIRECTION_REVERSE : MOTOR_DIRECTION_NORMAL;
}

static Motor_Reverse_Flag_e ReverseWheelMotorDirection(uint8_t wheel)
{
    return (WheelMotorDirection(wheel) == MOTOR_DIRECTION_REVERSE) ? MOTOR_DIRECTION_NORMAL : MOTOR_DIRECTION_REVERSE;
}

static float NormalizeRad(float rad)
{
    while (rad > PI)
        rad -= 2.0f * PI;
    while (rad < -PI)
        rad += 2.0f * PI;
    return rad;
}

static float NormalizeDeg(float deg)
{
    while (deg > 180.0f)
        deg -= 360.0f;
    while (deg < -180.0f)
        deg += 360.0f;
    return deg;
}

static float NormalizeUnsignedDeg(float deg)
{
    while (deg >= 360.0f)
        deg -= 360.0f;
    while (deg < 0.0f)
        deg += 360.0f;
    return deg;
}

static void ChassisEnable(void)
{
    LKMotorEnable(wheel_motor[CHASSIS_LEFT].motor);
    LKMotorEnable(wheel_motor[CHASSIS_RIGHT].motor);
    DJIMotorEnable(steer_motor[CHASSIS_LEFT].motor);
    DJIMotorEnable(steer_motor[CHASSIS_RIGHT].motor);
}

static void ChassisStop(void)
{
    LKMotorStop(wheel_motor[CHASSIS_LEFT].motor);
    LKMotorStop(wheel_motor[CHASSIS_RIGHT].motor);
    DJIMotorStop(steer_motor[CHASSIS_LEFT].motor);
    DJIMotorStop(steer_motor[CHASSIS_RIGHT].motor);
}

static void ResetSteerFindZeroState(void)
{
    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; i++)
    {
        // Re-enter zero finding: wait for the next light-gate edge and stop wheel drive.
        LightGateReset(light_gate[i]);
        steer_motor[i].find_zero_flag = 0;
        steer_motor[i].zero_edge_type = 0;
        steer_motor[i].motor->motor_settings.outer_loop_type = SPEED_LOOP;
        wheel_motor[i].motor->motor_settings.motor_reverse_flag = WheelMotorDirection(i);
        DJIMotorSetRef(steer_motor[i].motor, 0.0f);
        LKMotorSetRef(wheel_motor[i].motor, 0.0f);
    }
}

static void SteerFindZeroOne(uint8_t wheel)
{
    uint8_t edge;

    if (steer_motor[wheel].find_zero_flag)
    {
        steer_motor[wheel].motor->motor_settings.outer_loop_type = ANGLE_LOOP;
        DJIMotorSetRef(steer_motor[wheel].motor, 0.0f);
        return;
    }

    edge = LightGateUpdate(light_gate[wheel]);
    if (edge == LIGHT_GATE_BLOCKED_TO_CLEAR || edge == LIGHT_GATE_CLEAR_TO_BLOCKED)
    {
        // Edge direction marks which mechanical side crossed the gate, and selects the wheel sign.
        steer_motor[wheel].zero_angle = steer_motor[wheel].motor->measure.total_angle;
        steer_motor[wheel].zero_edge_type = (edge == LIGHT_GATE_BLOCKED_TO_CLEAR) ? 1 : 0;
        steer_motor[wheel].find_zero_flag = 1;
        steer_motor[wheel].motor->motor_settings.outer_loop_type = ANGLE_LOOP;
        wheel_motor[wheel].motor->motor_settings.motor_reverse_flag =
            (edge == LIGHT_GATE_BLOCKED_TO_CLEAR) ? WheelMotorDirection(wheel) : ReverseWheelMotorDirection(wheel);
        DJIMotorSetRef(steer_motor[wheel].motor, 0.0f);
        LKMotorSetRef(wheel_motor[wheel].motor, 0.0f);
        return;
    }

    steer_motor[wheel].motor->motor_settings.outer_loop_type = SPEED_LOOP;
    DJIMotorSetRef(steer_motor[wheel].motor, STEER_FIND_ZERO_SPEED);
}

static void SteerFindZero(void)
{
    SteerFindZeroOne(CHASSIS_RIGHT);
    SteerFindZeroOne(CHASSIS_LEFT);
}

static uint8_t SteerFindZeroDone(void)
{
    return steer_motor[CHASSIS_LEFT].find_zero_flag && steer_motor[CHASSIS_RIGHT].find_zero_flag;
}

static void SteerAngleFeedUpdate(void)
{
    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; i++)
    {
        steer_motor[i].now_total_angle =
            (steer_motor[i].motor->measure.total_angle - steer_motor[i].zero_angle) / REDUCTION_RATIO_STEER -
            light_gate_error[i][steer_motor[i].zero_edge_type];
        steer_motor[i].now_single_angle = NormalizeUnsignedDeg(steer_motor[i].now_total_angle);
        steer_motor[i].now_total_rad = steer_motor[i].now_total_angle * DEGREE_2_RAD;
        steer_motor[i].now_single_rad = NormalizeRad(steer_motor[i].now_single_angle * DEGREE_2_RAD);
    }
}

static void SteerNearestTransposition(void)
{
    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; i++)
    {
        // Turn the steering motor through the nearest equivalent angle; reverse wheel speed if over 90 deg.
        float delta_rad = NormalizeRad(steer_motor[i].target_rad - steer_motor[i].now_single_rad);

        if (delta_rad > PI / 2.0f)
        {
            delta_rad -= PI;
            wheel_motor[i].target_speed_rad_s = -wheel_motor[i].target_speed_rad_s;
        }
        else if (delta_rad < -PI / 2.0f)
        {
            delta_rad += PI;
            wheel_motor[i].target_speed_rad_s = -wheel_motor[i].target_speed_rad_s;
        }

#if CHASSIS_STEER_COSINE_OPTIMIZATION
        wheel_motor[i].target_speed_rad_s *= arm_cos_f32(delta_rad);
#endif

        steer_motor[i].target_angle = steer_motor[i].now_total_angle + delta_rad * RAD_2_DEGREE;
    }
}

static void ChassisKinematicsInverse(void)
{
    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; i++)
    {
        // Half-steer inverse kinematics: each wheel gets a target steering angle and wheel speed.
        float wheel_vx = chassis_vx_ref;
        float wheel_vy = chassis_vy_ref - wheel_to_core[i] * chassis_wz_ref * arm_cos_f32(wheel_azimuth[i]);
        float wheel_speed = sqrtf(wheel_vx * wheel_vx + wheel_vy * wheel_vy);

        wheel_motor[i].target_speed_rad_s = wheel_speed / (RADIUS_WHEEL / 1000.0f);
        if (wheel_speed <= 0.0001f)
            steer_motor[i].target_rad = steer_motor[i].now_single_rad;
        else
            steer_motor[i].target_rad = NormalizeRad(atan2f(wheel_vy, wheel_vx) - PI / 2.0f);
    }

    SteerNearestTransposition();
}

static void LimitChassisOutput(void)
{
    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; i++)
    {
        LKMotorSetRef(wheel_motor[i].motor, wheel_motor[i].target_speed_rad_s);
        DJIMotorSetRef(steer_motor[i].motor, steer_motor[i].target_angle);
    }
}

static void UpdateChassisReference(void)
{
    // offset_angle comes from the gimbal IMU yaw relative to the power-on forward direction.
    float offset_rad = NormalizeDeg(chassis_cmd_recv.offset_angle) * DEGREE_2_RAD;
    float cos_theta = arm_cos_f32(offset_rad);
    float sin_theta = arm_sin_f32(offset_rad);

    chassis_vx_ref = (chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta) / 1000.0f;
    chassis_vy_ref = (chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta) / 1000.0f;

    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW:
        chassis_wz_ref = 0.0f;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_wz_ref = -CHASSIS_FOLLOW_KP * NormalizeDeg(chassis_cmd_recv.offset_angle);
        if (chassis_wz_ref > CHASSIS_FOLLOW_MAX_WZ_RAD_S)
            chassis_wz_ref = CHASSIS_FOLLOW_MAX_WZ_RAD_S;
        if (chassis_wz_ref < -CHASSIS_FOLLOW_MAX_WZ_RAD_S)
            chassis_wz_ref = -CHASSIS_FOLLOW_MAX_WZ_RAD_S;
        break;
    case CHASSIS_ROTATE:
        chassis_wz_ref = CHASSIS_ROTATE_WZ_RAD_S;
        break;
    default:
        chassis_wz_ref = chassis_cmd_recv.wz;
        break;
    }
}

void ChassisInit(void)
{
    Motor_Init_Config_s steer_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 60.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .IntegralLimit = 6000.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 16384.0f,
            },
            .speed_PID = {
                .Kp = 3.0f,
                .Ki = 1.0f,
                .Kd = 0.0f,
                .IntegralLimit = 2000.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 16384.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .motor_type = M3508,
    };

    Motor_Init_Config_s wheel_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 180.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .IntegralLimit = 500.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                .MaxOut = 1500.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .motor_type = LK9025,
    };

    light_gate[CHASSIS_LEFT] = LightGateInit(light_gate_l_Pin);
    light_gate[CHASSIS_RIGHT] = LightGateInit(light_gate_r_Pin);

    for (uint8_t i = 0; i < CHASSIS_WHEEL_COUNT; i++)
    {
        steer_config.can_init_config.tx_id = i + 1;
        steer_motor[i].motor = DJIMotorInit(&steer_config);
        steer_motor[i].motor->motor_controller.other_angle_feedback_ptr = &steer_motor[i].now_total_angle;

        wheel_config.can_init_config.tx_id = i + 1;
        wheel_config.controller_setting_init_config.motor_reverse_flag = WheelMotorDirection(i);
        wheel_motor[i].motor = LKMotorInit(&wheel_config);
    }

    ResetSteerFindZeroState();

#ifdef CHASSIS_BOARD
    chassis_imu_data = INS_Init();
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chassis_can_comm = CANCommInit(&comm_conf);
    (void)chassis_imu_data;
#endif

#ifdef ONE_BOARD
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif

    ChassisStop();
}

void ChassisTask(void)
{
    static chassis_mode_e last_chassis_mode = CHASSIS_ZERO_FORCE;

#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif

#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chassis_can_comm);
    if (CANCommIsOnline(chassis_can_comm) == 0)
    {
        memset(&chassis_cmd_recv, 0, sizeof(chassis_cmd_recv));
        chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;
    }
#endif

    if (chassis_cmd_recv.chassis_mode == CHASSIS_FIND_ZERO &&
        last_chassis_mode != CHASSIS_FIND_ZERO)
    {
        ResetSteerFindZeroState();
    }
    last_chassis_mode = chassis_cmd_recv.chassis_mode;

    SteerAngleFeedUpdate();

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {
        ChassisStop();
    }
    else if (!SteerFindZeroDone() || chassis_cmd_recv.chassis_mode == CHASSIS_FIND_ZERO)
    {
        // Do not drive the wheels until both steering axes have locked their light-gate zero.
        DJIMotorEnable(steer_motor[CHASSIS_LEFT].motor);
        DJIMotorEnable(steer_motor[CHASSIS_RIGHT].motor);
        LKMotorStop(wheel_motor[CHASSIS_LEFT].motor);
        LKMotorStop(wheel_motor[CHASSIS_RIGHT].motor);
        SteerFindZero();
    }
    else
    {
        ChassisEnable();
        UpdateChassisReference();
        ChassisKinematicsInverse();
        LimitChassisOutput();
    }

#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif

#ifdef CHASSIS_BOARD
    CANCommSend(chassis_can_comm, (void *)&chassis_feedback_data);
#endif
}
