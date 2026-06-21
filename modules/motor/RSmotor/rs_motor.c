/**
 * @file rs_motor.c
 * @author yjf 
 * @brief 鐏佃冻鐢垫満c鏂囦欢
 * @version 0.1
 * @date 2025-12-09
 * 
 * @copyright Copyright (c) 2025
 * 
 */
#include "rs_motor.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "cmsis_os.h"
#include "string.h"
#include "user_lib.h"
#include "daemon.h"
#include "stdlib.h"

static uint8_t idx = 0;
static RSMotorInstance *rs_motor_instance[RS_MOTOR_CNT] = {NULL};
static osThreadId rs_task_handle[RS_MOTOR_CNT];

static CANInstance *sender_instance;

/* 涓や釜鐢ㄤ簬灏唘int鍊煎拰float鍊艰繘琛屾槧灏勭殑鍑芥暟,鍦ㄨ瀹氬彂閫佸€煎拰瑙ｆ瀽鍙嶉鍊兼椂浣跨敤 */
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

static float uint_to_float(uint16_t x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x) * span / ((float)((1 << bits) - 1)) + offset;
}

static void DecodeRSMotor(CANInstance *motor_can)
{
    uint16_t tmp; // 鐢ㄤ簬鏆傚瓨瑙ｆ瀽鍊?绋嶅悗杞崲鎴恌loat鏁版嵁
    uint8_t *rxbuff = motor_can->rx_buff;
    RSMotorInstance *motor = (RSMotorInstance *)motor_can->id;
    RS_Motor_Measure_s *measure = &(motor->measure); // 灏哻an瀹炰緥涓繚瀛樼殑id杞崲鎴愮數鏈哄疄渚嬬殑鎸囬拡

    motor->feedback_received = 1;
    if (motor->daemon != NULL) {
        DaemonReload(motor->daemon);
    }
    if (motor->was_lost && motor->feedback_only == 0)
    {
        // 鐢垫満鏂數鎭㈠鍚庣殑绗竴甯у弽棣堝埌鏉ユ椂锛岀珛鍗宠ˉ鍙戜竴娆′娇鑳藉懡浠?        RSMotorSetMode(RS_CMD_MOTOR_MODE, motor);
        motor->was_lost = 0;
        motor->lost_cnt = 0;
    }

    measure->last_position = measure->position;
    // 瑙ｆ瀽ID
    motor->measure.id = rxbuff[0];
    // 瑙ｆ瀽瑙掑害 (Byte1-2)
    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
    measure->position = uint_to_float(tmp, RS_P_MIN, RS_P_MAX, 16);
    // 瑙ｆ瀽閫熷害 (Byte3 鍜?Byte4[7-4])
    tmp = (uint16_t)((rxbuff[3] << 4) | (rxbuff[4] >> 4));
    measure->velocity = uint_to_float(tmp, RS_V_MIN, RS_V_MAX, 12);

    // 瑙ｆ瀽鎵煩 (Byte4[3-0] 鍜?Byte5)
    tmp = (uint16_t)(((rxbuff[4] & 0x0F) << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, RS_T_MIN, RS_T_MAX, 12);

    // 瑙ｆ瀽娓╁害 (Byte6-7)
    measure->temperature = (float)((rxbuff[6] << 8) | rxbuff[7]) * 0.1f;
}

void RSMotorSetMode(RSMotor_Mode_e cmd, RSMotorInstance *motor)
{
    if (motor == NULL || motor->feedback_only) {
        return;
    }
    memset(motor->motor_can_instance->tx_buff, 0xff, 7);  // 鍙戦€佺數鏈烘寚浠ょ殑鏃跺€欏墠闈?bytes閮芥槸0xff
    motor->motor_can_instance->tx_buff[7] = (uint8_t)cmd; // 鏈€鍚庝竴浣嶆槸鍛戒护id
    CANTransmit(motor->motor_can_instance, 1);
}

void RSMotorCaliEncoder(RSMotorInstance *motor)
{
    RSMotorSetMode(RS_CMD_ZERO_POSITION, motor);
    DWT_Delay(0.1);
}
static void RSMotorLostCallback(void *motor_ptr)
{
    RSMotorInstance *motor = (RSMotorInstance *)motor_ptr;
    uint16_t can_bus = motor->motor_can_instance->can_handle == &hcan1 ? 1 : 2;
    LOGWARNING("[rs_motor] Motor lost, can bus [%d] , id [%d]", can_bus, motor->motor_can_instance->tx_id);
    motor->was_lost = 1;
    motor->lost_cnt++;

    // 绂荤嚎鍚庡厛绔嬪嵆閲嶈瘯涓€娆★紝鍚庣画姣?0娆″洖璋冨啀閲嶈瘯涓€娆★紝闄嶄綆鎬荤嚎鍘嬪姏
    if (motor->lost_cnt == 1 || (motor->lost_cnt % 10 == 0))
        RSMotorSetMode(RS_CMD_MOTOR_MODE, motor);
    // DWT_Delay(0.1);   //涓嶇煡寤舵椂鍚庢晥鏋滀細涓嶄細鍙樺ソ
}
void RSMotorChangeCanID(RSMotorInstance *motor, uint16_t can_id)
{
    memset(motor->motor_can_instance->tx_buff, 0xff, 6);  // 鍙戦€佺數鏈烘寚浠ょ殑鏃跺€欏墠闈?bytes閮芥槸0xff
    motor->motor_can_instance->tx_buff[6] = (uint8_t)can_id;
    motor->motor_can_instance->tx_buff[7] =  0xfa;
}
void RSMotorChangeMasterCanID(RSMotorInstance *motor, uint16_t can_id)
{
    memset(motor->motor_can_instance->tx_buff, 0xff, 6);  // 鍙戦€佺數鏈烘寚浠ょ殑鏃跺€欏墠闈?bytes閮芥槸0xff
    motor->motor_can_instance->tx_buff[6] = (uint8_t)can_id;
    motor->motor_can_instance->tx_buff[7] =  0x01;
}
RSMotorInstance *RSMotorInit(Motor_Init_Config_s *config)
{
    RSMotorInstance *instance = (RSMotorInstance *)malloc(sizeof(RSMotorInstance));
    memset(instance, 0, sizeof(RSMotorInstance));
    
    instance->motor_type = config->motor_type;                         // 鎴戜滑鐜板湪鍙娇鐢?RS05
    instance->motor_settings = config->controller_setting_init_config; // 姝ｅ弽杞?闂幆绫诲瀷绛?
    PIDInit(&instance->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&instance->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&instance->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    instance->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    instance->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    instance->motor_controller.current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;
    instance->motor_controller.speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;

    config->can_init_config.can_module_callback = DecodeRSMotor;
    config->can_init_config.id = instance; 
    instance->motor_can_instance = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s conf = {
        .callback = RSMotorLostCallback,
        .owner_id = instance,
        .reload_count = 10, //妫€娴嬪懆鏈?00ms
    };
    instance->daemon = DaemonRegister(&conf);

    // RSMotorEnable(instance);
    RSMotorSetMode(RS_CMD_MOTOR_MODE, instance);
    DWT_Delay(0.1);
    // RSMotorCaliEncoder(instance); // 灏嗗綋鍓嶇紪鐮佸櫒浣嶇疆浣滀负闆朵綅
    // DWT_Delay(0.1);

    // 鍒濆鍖栧畬鎴愬悗鍔犲叆瀹炰緥鏁扮粍
    rs_motor_instance[idx++] = instance;
    return instance;
}

RSMotorInstance *RSMotorFeedbackInit(CAN_Init_Config_s *config)
{
    RSMotorInstance *instance = (RSMotorInstance *)malloc(sizeof(RSMotorInstance));
    memset(instance, 0, sizeof(RSMotorInstance));

    instance->feedback_only = 1;
    config->can_module_callback = DecodeRSMotor;
    config->id = instance;
    instance->motor_can_instance = CANRegister(config);

    return instance;
}

void RSMotorSetRef(RSMotorInstance *motor, float ref)
{
    motor->motor_controller.pid_ref = ref;
}

void RSMotorEnable(RSMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
    if(motor->last_stop_flag==MOTOR_STOP&&motor->stop_flag==MOTOR_ENALBED)
    {
        RSMotorSetMode(RS_CMD_MOTOR_MODE, motor);
        // DWT_Delay(0.1);
    }
    motor->last_stop_flag=MOTOR_ENALBED;
}

void RSMotorStop(RSMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
    motor->last_stop_flag=MOTOR_STOP;
}

void RSMotorOuterLoop(RSMotorInstance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}

static void RSMotorPIDReset(PIDInstance *pid)
{
    pid->Measure = 0.0f;
    pid->Last_Measure = 0.0f;
    pid->Err = 0.0f;
    pid->Err1 = 0.0f;
    pid->Err2 = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_Last_Err = 0.0f;
    pid->Last_ITerm = 0.0f;
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Output = 0.0f;
    pid->Output_raw = 0.0f;
    pid->Last_Output = 0.0f;
    pid->Last_Dout = 0.0f;
    pid->Ref = 0.0f;
    pid->Last_Ref = 0.0f;
    pid->ERRORHandler.ERRORCount = 0;
    pid->ERRORHandler.ERRORType = PID_ERROR_NONE;
}

void RSMotorTask(void const *argument)
{
    float set, pid_measure, pid_ref;
    RSMotorInstance *motor = (RSMotorInstance *)argument;
    RS_Motor_Measure_s *measure = &motor->measure;
    Motor_Control_Setting_s *setting = &motor->motor_settings;
    CANInstance *motor_can = motor->motor_can_instance;
    uint16_t tmp;

    while (1)
    {
        pid_ref = motor->motor_controller.pid_ref;
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1;

        if ((setting->close_loop_type & (ANGLE_LOOP | SPEED_LOOP)) && setting->outer_loop_type == ANGLE_LOOP)
        {
            if (setting->angle_feedback_source == OTHER_FEED)
                pid_measure = *motor->motor_controller.other_angle_feedback_ptr;
            else
                pid_measure = measure->position;
            pid_ref = PIDCalculate(&motor->motor_controller.angle_PID, pid_measure, pid_ref);
        }

        if ((setting->close_loop_type & SPEED_LOOP) && setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP))
        {
            if (setting->feedforward_flag & SPEED_FEEDFORWARD)
                pid_ref += *motor->motor_controller.speed_feedforward_ptr;

            if (setting->speed_feedback_source == OTHER_FEED)
                pid_measure = *motor->motor_controller.other_speed_feedback_ptr;
            else
                pid_measure = measure->velocity;  
            // measure鍗曚綅鏄?掳/ s
            pid_ref = PIDCalculate(&motor->motor_controller.speed_PID, pid_measure, pid_ref);
        }

        if (setting->feedforward_flag & CURRENT_FEEDFORWARD)
            pid_ref += *motor->motor_controller.current_feedforward_ptr;
        if (setting->close_loop_type & CURRENT_LOOP)
        {
            pid_ref = PIDCalculate(&motor->motor_controller.current_PID, measure->torque, pid_ref);
        }

        if (setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            pid_ref *= -1;

        set = pid_ref;

        LIMIT_MIN_MAX(set, RS_T_MIN, RS_T_MAX);
        tmp = float_to_uint(set, RS_T_MIN, RS_T_MAX, 12);

        if (motor->stop_flag == MOTOR_STOP)
        {
            RSMotorPIDReset(&motor->motor_controller.angle_PID);
            RSMotorPIDReset(&motor->motor_controller.speed_PID);
            RSMotorPIDReset(&motor->motor_controller.current_PID);

            set = 0.0f;
        }

        RSMotorMITControl(motor, 0.0f, 0.0f, 0.0f, 0.0f, set);

        osDelay(1); // 1000Hz
    }
}
void RSMotorControlInit()
{
    // 鍒涘缓鎵€鏈夋敞鍐岀殑RS鐢垫満浠诲姟
    if (!idx)
        return;
        
    for (size_t i = 0; i < idx; i++)
    {
        char task_name[8];
        snprintf(task_name, sizeof(task_name), "rs%d", (int)i);
        
        osThreadDef(task_name, RSMotorTask, osPriorityNormal, 0, 128);
        rs_task_handle[i] = osThreadCreate(osThread(task_name), rs_motor_instance[i]);
    }
}

void RSMotorMITControl(RSMotorInstance *motor, float position, float velocity, float kp, float kd, float torque)
{
    if (motor == NULL || motor->feedback_only) {
        return;
    }
    uint8_t *tx_buff = motor->motor_can_instance->tx_buff;
    
    // 闄愬埗鍙傛暟鑼冨洿
    LIMIT_MIN_MAX(position, RS_P_MIN, RS_P_MAX);
    LIMIT_MIN_MAX(velocity, RS_V_MIN, RS_V_MAX);
    LIMIT_MIN_MAX(kp, 0, RS_KP_MAX);
    LIMIT_MIN_MAX(kd, 0, RS_KD_MAX);
    LIMIT_MIN_MAX(torque, RS_T_MIN, RS_T_MAX);
    
    // 鎵撳寘MIT鎺у埗鏁版嵁
    uint16_t position_uint = float_to_uint(position, RS_P_MIN, RS_P_MAX, 16);
    uint16_t velocity_uint = float_to_uint(velocity, RS_V_MIN, RS_V_MAX, 12);
    uint16_t kp_uint = float_to_uint(kp, 0, RS_KP_MAX, 12);
    uint16_t kd_uint = float_to_uint(kd, 0, RS_KD_MAX, 12);
    uint16_t torque_uint = float_to_uint(torque, RS_T_MIN, RS_T_MAX, 12);
    
    tx_buff[0] = (position_uint >> 8) & 0xFF;
    tx_buff[1] = position_uint & 0xFF;
    tx_buff[2] = (velocity_uint >> 4) & 0xFF;
    tx_buff[3] = ((velocity_uint & 0x0F) << 4) | ((kp_uint >> 8) & 0x0F);
    tx_buff[4] = kp_uint & 0xFF;
    tx_buff[5] = (kd_uint >> 4) & 0xFF;
    tx_buff[6] = ((kd_uint & 0x0F) << 4) | ((torque_uint >> 8) & 0x0F);
    tx_buff[7] = torque_uint & 0xFF;
    
    CANTransmit(motor->motor_can_instance, 1);
}
