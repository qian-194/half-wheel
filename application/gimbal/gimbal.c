#include "gimbal.h"
#include "robot_def.h"
#include "rs_motor.h"
#include "dmmotor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"


static attitude_t *gimba_IMU_data; // 云台IMU数据
static RSMotorInstance *yaw_motor;
static DMMotorInstance *pitch_down_motor;
static DMMotorInstance *pitch_up_motor;
static float pitch_up_zero_angle_deg;
static float pitch_up_relative_angle_deg;
static uint8_t pitch_up_zero_inited;

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static BMI088Instance *bmi088; // 云台IMU

static void UpdatePitchUpRelativeAngle(void)
{
    float pitch_up_angle_deg;

    if (pitch_up_motor == NULL)
        return;

    pitch_up_angle_deg = pitch_up_motor->measure.position * RAD_2_DEGREE;
    if (!pitch_up_zero_inited)
    {
        if (DaemonIsOnline(pitch_up_motor->motor_daemon))
        {
            pitch_up_zero_angle_deg = pitch_up_angle_deg;
            pitch_up_zero_inited = 1;
        }
        pitch_up_relative_angle_deg = 0.0f;
        return;
    }

    pitch_up_relative_angle_deg = pitch_up_angle_deg - pitch_up_zero_angle_deg;
}

void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

    // YAW, can1, RS05
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
            .rx_id = 0xfd,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 8,
                .Ki = 0,
                .Kd = 0,
                .DeadBand = 0.1f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 50,
                .Ki = 200,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000,
                .MaxOut = 5,
            },
            // Yaw position/speed loops use IMU feedback, not the RS encoder.
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .motor_type = RS05,
    };

    // PITCH down, can2, DM4310. Current DM path keeps the motor module in open loop.
    Motor_Init_Config_s pitch_down_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1,
            .rx_id = 0x11,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .motor_type = DM4310,
    };

    // PITCH up, can2, DM4310. First online motor angle is treated as 0 deg.
    Motor_Init_Config_s pitch_up_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
            .rx_id = 0x12,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 4.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .DeadBand = 0.1f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 50.0f,
                .MaxOut = 180.0f,
            },
            .speed_PID = {
                .Kp = 0.02f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .DeadBand = 0.2f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 1.0f,
                .MaxOut = 3.0f,
            },
            .other_angle_feedback_ptr = &pitch_up_relative_angle_deg,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .motor_type = DM4310,
    };

    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = RSMotorInit(&yaw_config);
    pitch_down_motor = DMMotorInit(&pitch_down_config);
    pitch_up_motor = DMMotorInit(&pitch_up_config);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    UpdatePitchUpRelativeAngle();

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        RSMotorStop(yaw_motor);
        DMMotorStop(pitch_down_motor);
        DMMotorStop(pitch_up_motor);
        break;
    // 使用IMU反馈控制yaw；是否小陀螺只影响底盘模式，不改变云台yaw闭环来源。
    case GIMBAL_GYRO_MODE:
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        RSMotorEnable(yaw_motor);
        DMMotorEnable(pitch_down_motor);
        DMMotorEnable(pitch_up_motor);
        
        RSMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        DMMotorSetRef(pitch_down_motor, 0.0f);
        DMMotorSetRef(pitch_up_motor, pitch_up_zero_inited ? gimbal_cmd_recv.pitch : 0.0f);
        break;
    default:
        break;
    }
    // CMD uses gimbal_imu_data.YawTotalAngle to build chassis offset; RS angle is kept for debug/telemetry.
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.position;
    gimbal_feedback_data.yaw_motor_feedback_valid = yaw_motor->feedback_received;
    
    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
