// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
#include "imageRoad.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data; // 遥控器数据,初始化时返回
static ImageRoad_RC_t *imageRoad_rc; // 图传遥控器数据
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
static Vision_Send_s vision_send_data;  // 视觉发送数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态
static uint8_t image_gyro_toggle;  // fn_l按一次进入小陀螺，再按一次退出

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
void RobotCMDInit()
{
    rc_data = RemoteControlInit(&huart3);        // 遥控器数据初始化,获取数据指针赋值
    imageRoad_rc = ImageRoadTaskInit(&huart1);   // 图传遥控器数据初始化,获取数据指针赋值
    // vision_recv_data = VisionInit(&huart1); // 视觉通信串口

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    static uint8_t yaw_zero_inited = 0;
    static float yaw_zero_angle = 0.0f;
    float angle, offset;

    if (!gimbal_fetch_data.yaw_motor_feedback_valid)
    {
        if (!yaw_zero_inited)
            chassis_cmd_send.offset_angle = 0.0f;
        return;
    }

    angle = (float)gimbal_fetch_data.yaw_motor_single_round_angle;
    if (!yaw_zero_inited)
    {
        yaw_zero_angle = angle;
        yaw_zero_inited = 1;
    }

    offset = angle - yaw_zero_angle;
    if (offset > 180.0f)
        offset -= 360.0f;
    else if (offset < -180.0f)
        offset += 360.0f;

    chassis_cmd_send.offset_angle = offset;
}
uint8_t imageRC_Scan(uint8_t mode)
{
    static uint8_t key_up = 1; // 按键按松开标志
    if (mode)
        key_up = 1; // 支持连按
    if (key_up && (imageRoad_rc[TEMP].rc.pause || imageRoad_rc[TEMP].rc.trigger || imageRoad_rc[TEMP].rc.fn_l || imageRoad_rc[TEMP].rc.fn_r))
    {
        key_up = 0;
        if (imageRoad_rc[TEMP].rc.pause)
            return 1;
        else if (imageRoad_rc[TEMP].rc.trigger)
            return 2;
        else if (imageRoad_rc[TEMP].rc.fn_l)
            return 3;
        else if (imageRoad_rc[TEMP].rc.fn_r)
            return 4;
    }
    else if (!imageRoad_rc[TEMP].rc.pause && !imageRoad_rc[TEMP].rc.trigger && !imageRoad_rc[TEMP].rc.fn_l && !imageRoad_rc[TEMP].rc.fn_r)
        key_up = 1;
    return 0; // 无按键按下
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置 现在是图传遥控器的控制结构
 *
 */
static void RemoteControlSet()
{
    if (imageRC_Scan(0) == 3)
    {
        image_gyro_toggle = !image_gyro_toggle;
    }

    if (imageRoad_rc[TEMP].rc.mode_sw == 0) //现在设定sw=0是急停的模式
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        gimbal_cmd_send.PASSHOLE_mode = PASSING;
        return;
    }
    // 水平开关中间是不抬头但是底盘可控
    if (imageRoad_rc[TEMP].rc.mode_sw == 1)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.PASSHOLE_mode = PASSING;
        chassis_cmd_send.vx = 8.0f * (float)imageRoad_rc[TEMP].rc.rocker_l1;
        chassis_cmd_send.vy = 8.0f * (float)imageRoad_rc[TEMP].rc.rocker_l_;
    }
    // 水平开关最最右是抬头模式,底盘受控制
    if (imageRoad_rc[TEMP].rc.mode_sw == 2)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
        if (image_gyro_toggle)
        {
            chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
            gimbal_cmd_send.pitch = 0.001f * (float)imageRoad_rc[TEMP].rc.rocker_r1;
            gimbal_cmd_send.yaw = 0.001f * (float)imageRoad_rc[TEMP].rc.rocker_r_;
        }
        else
        {
            chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            chassis_cmd_send.vx = 8.0f * (float)imageRoad_rc[TEMP].rc.rocker_l1;
            chassis_cmd_send.vy = 8.0f * (float)imageRoad_rc[TEMP].rc.rocker_l_;
            gimbal_cmd_send.pitch = 0.001f * (float)imageRoad_rc[TEMP].rc.rocker_r1;
            gimbal_cmd_send.yaw = 0.001f * (float)imageRoad_rc[TEMP].rc.rocker_r_;
        }
        gimbal_cmd_send.PASSHOLE_mode = RISING;
    }
    
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
    if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 遥控器右侧开关为[上],恢复正常运行
    if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
    }
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试还是键鼠
    if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
        RemoteControlSet();
    else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
        MouseKeySet();

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
