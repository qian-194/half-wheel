# 底盘基础运动学、初始化、双板通信与云台板链路提取

> 范围说明：本文只标注当前项目中底盘基础运动学、初始化、双板通信和云台板命令链路的位置。
> 不展开动力学逆解与功率模型细节；`Kinematics_Dynamics_Inverse_Calculate()`、功率限制、电流分配只作为流程中的后续处理点标注。

## 1. 编译目标与共享数据结构

位置：`application/robot_def.h`

- 当前工程启用底盘板  
  位置：`application/robot_def.h:36`
  - `#define CHASSIS_BOARD`
  - 若编译云台板，相关链路由 `GIMBAL_BOARD` 条件编译启用。

- 舵轮基础几何与机构参数  
  位置：`application/robot_def.h:61-69`
  - `WHEEL_BASE`
  - `TRACK_WIDTH`
  - `CENTER_GIMBAL_OFFSET_X`
  - `CENTER_GIMBAL_OFFSET_Y`
  - `RADIUS_WHEEL`
  - `REDUCTION_RATIO_WHEEL`
  - `REDUCTION_RATIO_STEER`

- 舵轮就近转位余弦优化开关  
  位置：`application/robot_def.h:21`
  - `CHASSIS_STEER_COSINE_OPTIMIZATION`

- 云台 yaw 相对角读取与对齐参数  
  位置：`application/robot_def.h:23-29`
  - `CHASSIS_YAW_RS_CAN_TX_ID`
  - `CHASSIS_YAW_RS_CAN_RX_ID`
  - `CHASSIS_YAW_RS_ALIGN_ANGLE_RAD`
  - `CHASSIS_YAW_RS_DIRECTION`
  - `CHASSIS_FOLLOW_TARGET_OFFSET_DEG`

- 云台板发送给底盘板的控制结构体  
  位置：`application/robot_def.h:179-193`
  - `Chassis_Ctrl_Cmd_s`
  - `vx`
  - `vy`
  - `chassis_mode`
  - `vision_mode`
  - `hole_passing_mode`
  - `key_shift`
  - `friction_mode`
  - `shoot_mode`
  - `shoot_rate`

- 底盘板回传给云台板的反馈结构体  
  位置：`application/robot_def.h:225-241`
  - `Chassis_Upload_Data_s`
  - 当前和运动学/双板反馈直接相关的是：
    - `follow_complete_flag`
    - `real_vx`
    - `real_vy`

- 命令层发送给云台应用的控制结构体  
  位置：`application/robot_def.h:195-203`
  - `Gimbal_Ctrl_Cmd_s`
  - `yaw`
  - `pitch`
  - `chassis_rotate_wz`
  - `gimbal_mode`

- 云台应用回传给命令层的反馈结构体  
  位置：`application/robot_def.h:244-248`
  - `Gimbal_Upload_Data_s`
  - `gimbal_imu_data`
  - `yaw_motor_single_round_angle`

## 2. 全局初始化与任务入口

位置：`application/robot.c`

- `RobotInit()`  
  位置：`application/robot.c:23`

- BSP 初始化  
  位置：`application/robot.c:30`
  - `BSPInit()`

- 云台板或单板时初始化命令层、云台和发射  
  位置：`application/robot.c:32-35`
  - `RobotCMDInit()`
  - `GimbalInit()`
  - `ShootInit()`

- 底盘板或单板时初始化底盘  
  位置：`application/robot.c:38-39`
  - `ChassisInit()`

- 创建 RTOS 任务  
  位置：`application/robot.c:42`
  - `OSTaskInit()`

- 周期主任务入口  
  位置：`application/robot.c:48-57`
  - 云台板或单板：`RobotCMDTask()`、`GimbalTask()`、`ShootTask()`
  - 底盘板或单板：`ChassisTask()`

## 3. RTOS 任务调度

位置：`application/robot_task.h`

- 创建任务入口  
  位置：`application/robot_task.h:36`
  - `OSTaskInit()`

- 姿态解算任务  
  位置：`application/robot_task.h:57-67`
  - `StartINSTASK()`
  - 周期调用 `INS_Task()`

- 电机控制任务  
  位置：`application/robot_task.h:76-84`
  - `StartMOTORTASK()`
  - 周期调用 `MotorControlTask()`

- 机器人核心任务  
  位置：`application/robot_task.h:112-127`
  - `StartROBOTTASK()`
  - 周期调用 `RobotTask()`
  - `osDelay(2)`，当前注释为约 200Hz

## 4. 双板通信通用模块

位置：`modules/can_comm/can_comm.h`、`modules/can_comm/can_comm.c`

- CANComm 实例结构体  
  位置：`modules/can_comm/can_comm.h:26-44`
  - 发送缓存：`raw_sendbuf`
  - 接收缓存：`raw_recvbuf`
  - 解包数据：`unpacked_recv_data`
  - 更新标志：`update_flag`
  - 在线检测：`comm_daemon`

- 初始化配置结构体  
  位置：`modules/can_comm/can_comm.h:48-55`
  - `CANComm_Init_Config_s`
  - `can_config`
  - `send_data_len`
  - `recv_data_len`
  - `daemon_count`

- 初始化函数  
  位置：`modules/can_comm/can_comm.c:80-103`
  - `CANCommInit()`
  - 根据 `send_data_len` 和 `recv_data_len` 构造发送/接收包长。
  - 注册 daemon 用于在线检测。

- 发送函数  
  位置：`modules/can_comm/can_comm.c:106-124`
  - `CANCommSend()`
  - 将结构体数据复制到发送缓存。
  - 计算 CRC8。
  - 超过单帧长度时分包发送。

- 接收函数  
  位置：`modules/can_comm/can_comm.c:125-128`
  - `CANCommGet()`
  - 返回 `unpacked_recv_data`。
  - 读取后清除 `update_flag`。

- 在线检测  
  位置：`modules/can_comm/can_comm.c:131-133`
  - `CANCommIsOnline()`
  - 通过 daemon 判断通信是否在线。

## 5. 云台板命令层与双板发送链路

位置：`application/cmd/robot_cmd.c`

- 云台板条件编译下声明双板通信实例  
  位置：`application/cmd/robot_cmd.c:34-36`
  - `#ifdef GIMBAL_BOARD`
  - `static CANCommInstance *cmd_can_comm`

- 命令层维护的底盘命令和底盘反馈  
  位置：`application/cmd/robot_cmd.c:43-44`
  - `chassis_cmd_send`
  - `chassis_fetch_data`

- 命令层初始化入口  
  位置：`application/cmd/robot_cmd.c:100-129`
  - `RobotCMDInit()`

- 命令层和云台应用的本板 pub/sub  
  位置：`application/cmd/robot_cmd.c:109-112`
  - 发布 `gimbal_cmd`
  - 订阅 `gimbal_feed`
  - 发布 `shoot_cmd`
  - 订阅 `shoot_feed`

- 云台板双板 CANComm 初始化  
  位置：`application/cmd/robot_cmd.c:118-128`
  - `can_handle = &hcan1`
  - `tx_id = 0x312`
  - `rx_id = 0x311`
  - 接收长度：`sizeof(Chassis_Upload_Data_s)`
  - 发送长度：`sizeof(Chassis_Ctrl_Cmd_s)`
  - `cmd_can_comm = CANCommInit(&comm_conf)`

- 遥控器右拨杆生成底盘模式  
  位置：`application/cmd/robot_cmd.c:208-227`
  - 中位：`CHASSIS_FOLLOW_GIMBAL_YAW`
  - 下位：`CHASSIS_NO_FOLLOW`
  - 上位：`CHASSIS_ROTATE`

- 遥控器摇杆生成底盘平移速度命令  
  位置：`application/cmd/robot_cmd.c:230-232`
  - `chassis_cmd_send.vy`
  - `chassis_cmd_send.vx`

- 停止状态下清零底盘模式  
  位置：`application/cmd/robot_cmd.c:255-257`
  - `chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE`

- imageRoad 输入生成底盘速度和模式  
  位置：`application/cmd/robot_cmd.c:291-307`
  - `chassis_cmd_send.vy`
  - `chassis_cmd_send.vx`
  - `CHASSIS_ZERO_FORCE`
  - `CHASSIS_FOLLOW_GIMBAL_YAW`

- 云台板周期任务入口  
  位置：`application/cmd/robot_cmd.c:666-739`
  - `RobotCMDTask()`

- 云台板接收底盘反馈  
  位置：`application/cmd/robot_cmd.c:672-674`
  - `chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm)`

- 命令层读取本板云台反馈  
  位置：`application/cmd/robot_cmd.c:675-676`
  - `SubGetMessage(shoot_feed_sub, &shoot_fetch_data)`
  - `SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data)`

- 云台板发送底盘命令到底盘板  
  位置：`application/cmd/robot_cmd.c:734-736`
  - `CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send)`

- 命令层发送云台/发射本板命令  
  位置：`application/cmd/robot_cmd.c:737-738`
  - `PubPushMessage(shoot_cmd_pub, ...)`
  - `PubPushMessage(gimbal_cmd_pub, ...)`

## 6. 云台应用链路

位置：`application/gimbal/gimbal.c`

- 云台应用初始化入口  
  位置：`application/gimbal/gimbal.c:21-110`
  - `GimbalInit()`

- 云台 IMU 初始化  
  位置：`application/gimbal/gimbal.c:21-23`
  - `gimba_IMU_data = INS_Init()`

- 云台应用 pub/sub 注册  
  位置：`application/gimbal/gimbal.c:108-109`
  - 发布 `gimbal_feed`
  - 订阅 `gimbal_cmd`

- 云台应用周期任务入口  
  位置：`application/gimbal/gimbal.c:113-170`
  - `GimbalTask()`

- 云台反馈数据填充  
  位置：`application/gimbal/gimbal.c:165-166`
  - `gimbal_feedback_data.gimbal_imu_data`
  - `gimbal_feedback_data.yaw_motor_single_round_angle`

- 云台反馈推送给命令层  
  位置：`application/gimbal/gimbal.c:169`
  - `PubPushMessage(gimbal_pub, &gimbal_feedback_data)`

说明：云台应用自身不直接负责双板 CAN 发送；双板底盘命令的发送点在 `application/cmd/robot_cmd.c` 的 `RobotCMDTask()` 中。

## 7. 底盘板初始化与双板接收链路

位置：`application/chassis/chassis.c`

- 底盘初始化函数  
  位置：`application/chassis/chassis.c:292-429`
  - `ChassisInit()`

- 光电门初始化  
  位置：`application/chassis/chassis.c:294-295`
  - `LightGateInit(light_gate_l_Pin)`
  - `LightGateInit(light_gate_r_Pin)`

- 底盘速度环 PID 初始化  
  位置：`application/chassis/chassis.c:303-326`
  - `chassis_pid_x`
  - `chassis_pid_y`
  - `chassis_pid_wz`

- 舵向电机配置  
  位置：`application/chassis/chassis.c:327-356`
  - 电机类型：`M3508`
  - 角度反馈来源：`OTHER_FEED`
  - 速度反馈来源：`MOTOR_FEED`
  - 外环默认：`SPEED_LOOP`
  - 闭环：`ANGLE_LOOP | SPEED_LOOP`

- 轮向电机配置  
  位置：`application/chassis/chassis.c:357-368`
  - 电机类型：`LK9015`
  - 外环：`OPEN_LOOP`
  - 闭环：`OPEN_LOOP`

- 两组舵轮实例初始化  
  位置：`application/chassis/chassis.c:369-381`
  - `DJIMotorInit()`
  - `LKMotorInit()`
  - 舵向角反馈指针绑定到 `Now_Total_Steer_Angle`
  - 轮向电机方向由 `WheelMotorDirection(i)` 决定

- 底盘 IMU 初始化  
  位置：`application/chassis/chassis.c:405-406`
  - `INS_Init()`

- 底盘板双板 CANComm 初始化  
  位置：`application/chassis/chassis.c:408-417`
  - `can_handle = &hcan1`
  - `tx_id = 0x311`
  - `rx_id = 0x312`
  - 接收长度：`sizeof(Chassis_Ctrl_Cmd_s)`
  - 发送长度：`sizeof(Chassis_Upload_Data_s)`
  - `chassis_can_comm = CANCommInit(&comm_conf)`

- 云台 yaw RS 电机反馈初始化  
  位置：`application/chassis/chassis.c:418-423`
  - `RSMotorFeedbackInit()`

## 8. 基础运动学函数位置

位置：`application/chassis/chassis.c`

- 舵向角反馈更新  
  位置：`application/chassis/chassis.c:476-485`
  - `SteerAngleFeedUpdate()`
  - 根据舵向电机总角度、零点角度、减速比、光电门误差计算：
    - `Now_Total_Steer_Angle`
    - `Now_Single_Steer_Angle`
    - `Now_Total_Steer_Rad`
    - `Now_Single_Steer_Rad`

- 运动学逆解  
  位置：`application/chassis/chassis.c:492-516`
  - `Kinematics_Inverse_Calculate()`
  - 输入：
    - `chassis_vx_ref`
    - `chassis_vy_ref`
    - `chassis_wz_ref`
  - 输出：
    - `motor_wheel[i]->Target_Wheel_Omega`
    - `motor_steer[i]->Target_Steer_Rad`
  - 末尾调用舵轮就近转位。

- 舵轮就近转位  
  位置：`application/chassis/chassis.c:632-657`
  - `Steer_Motor_Kinematics_Nearest_Transposition()`
  - 当目标角与当前角差值超过 `+/- PI/2` 时：
    - 目标舵角转补角
    - 目标轮速取反
  - 若开启 `CHASSIS_STEER_COSINE_OPTIMIZATION`，目标轮速乘以 `cos(delta_rad)`。

- 速度正解/估计  
  位置：`application/chassis/chassis.c:1038-1120`
  - `EstimateSpeed()`
  - 根据轮速反馈和当前舵角估计：
    - `Now_chassis_vx`
    - `Now_chassis_vy`
  - `Now_chassis_wz` 来自底盘 IMU Z 轴角速度。
  - 同时根据 IMU pitch/roll 更新姿态相关中间量。
  - 函数末尾计算速度环 PID 输出，但本文不展开后续动力学分配。

## 9. 角度与坐标变换辅助函数

位置：`application/chassis/chassis.c`

- 角度归一化到 `[-180, 180]`  
  位置：`application/chassis/chassis.c:1123`
  - `NormalizeAngle180()`

- 角度归一化到 `[-PI, PI]`  
  位置：`application/chassis/chassis.c:1134`
  - `NormalizeAnglePI()`

- 跟随模式误差角  
  位置：`application/chassis/chassis.c:1145-1147`
  - `GetFollowOffsetError()`
  - `offset_angle - CHASSIS_FOLLOW_TARGET_OFFSET_DEG`

- 平移控制坐标变换角  
  位置：`application/chassis/chassis.c:1150-1152`
  - `GetGimbalMoveTransformAngle()`
  - `CHASSIS_FOLLOW_TARGET_OFFSET_DEG - offset_angle`

- CHASSIS_BOARD 下从 RS yaw 电机获取云台-底盘夹角  
  位置：`application/chassis/chassis.c:1156`
  - `GetYawRSOffsetAngle()`

## 10. 底盘板控制主线

位置：`application/chassis/chassis.c`

- 底盘控制核心任务  
  位置：`application/chassis/chassis.c:1205-1504`
  - `ChassisTask()`

- 底盘板接收云台板底盘命令  
  位置：`application/chassis/chassis.c:1219-1225`
  - `chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chassis_can_comm)`
  - `CANCommIsOnline(chassis_can_comm)`
  - 双板通信离线时强制：
    - `chassis_mode = CHASSIS_ZERO_FORCE`
    - `vx = 0`
    - `vy = 0`

- 更新云台-底盘相对角  
  位置：`application/chassis/chassis.c:1228-1232`
  - `offset_angle = GetYawRSOffsetAngle(offset_angle)`

- 模式切换时重置找零状态  
  位置：`application/chassis/chassis.c:1234-1238`
  - 从其他模式进入 `CHASSIS_FIND_ZERO` 时调用 `ResetSteerFindZeroState()`

- 失能/使能电机  
  位置：`application/chassis/chassis.c:1240-1249`
  - `CHASSIS_ZERO_FORCE` 调用 `ChassisStop()`
  - 其他模式调用 `ChassisEnable()`

- 舵向未找零时强制进入找零模式  
  位置：`application/chassis/chassis.c:1250-1257`
  - 舵向电机使能
  - 轮向电机停止
  - `chassis_mode = CHASSIS_FIND_ZERO`

- 每周期更新舵向反馈  
  位置：`application/chassis/chassis.c:1258`
  - `SteerAngleFeedUpdate()`

- 模式处理  
  位置：`application/chassis/chassis.c:1260-1385`
  - `CHASSIS_FIND_ZERO`：执行 `SteerFindZero()`
  - `CHASSIS_NO_FOLLOW`：`chassis_wz_ref = 0`
  - `CHASSIS_FOLLOW_GIMBAL_YAW`：根据跟随误差角生成 `chassis_wz_ref`
  - `CHASSIS_ROTATE`：根据小陀螺策略生成 `chassis_wz_ref`

- 云台参考系命令转换到底盘参考系  
  位置：`application/chassis/chassis.c:1405-1417`
  - 用 `GetGimbalMoveTransformAngle()` 加角速度预测补偿得到 `final_offset_angle`
  - 计算：
    - `chassis_vx_ref`
    - `chassis_vy_ref`
  - 单位从 `mm/s` 转为 `m/s`

- 主运动学处理顺序  
  位置：`application/chassis/chassis.c:1422-1427`
  - `Kinematics_Inverse_Calculate()`
  - `EstimateSpeed()`
  - `Kinematics_Dynamics_Inverse_Calculate()`：本文不展开

- 后续输出处理与电机参考值下发  
  位置：`application/chassis/chassis.c:1438-1439`
  - `LimitChassisOutput()`
  - 本文不展开该函数内部功率模型和电流分配。

- 反馈速度转换回云台参考系  
  位置：`application/chassis/chassis.c:1447-1453`
  - 输出：
    - `chassis_feedback_data.real_vx`
    - `chassis_feedback_data.real_vy`

- 底盘板反馈发送到云台板  
  位置：`application/chassis/chassis.c:1497-1502`
  - `CANCommSend(chassis_can_comm, &chassis_feedback_data)`

## 11. 电机控制输出衔接

位置：`application/chassis/chassis.c`

- 使能底盘电机  
  位置：`application/chassis/chassis.c:1014-1020`
  - `ChassisEnable()`
  - 使能两个 LK 轮向电机和两个 DJI 舵向电机。

- 停止底盘电机  
  位置：`application/chassis/chassis.c:1024-1030`
  - `ChassisStop()`
  - 停止两个 LK 轮向电机和两个 DJI 舵向电机。

- 最终电机参考值下发点  
  位置：`application/chassis/chassis.c:718-723`
  - `LKMotorSetRef(motor_wheel[i]->motor, motor_wheel[i]->Target_Wheel_Current)`
  - `DJIMotorSetRef(motor_steer[i]->motor, motor_steer[i]->Target_Steer_Angle)`

## 12. 双板通信数据流总览

云台板到底盘板：

1. `RobotCMDTask()` 根据遥控器或 imageRoad 输入填充 `chassis_cmd_send`。
2. `application/cmd/robot_cmd.c:734-736` 调用 `CANCommSend(cmd_can_comm, &chassis_cmd_send)`。
3. 云台板 CANComm 配置为 `tx_id = 0x312`。
4. 底盘板 CANComm 配置为 `rx_id = 0x312`。
5. `application/chassis/chassis.c:1219` 通过 `CANCommGet(chassis_can_comm)` 读取为 `chassis_cmd_recv`。
6. `ChassisTask()` 使用 `vx / vy / chassis_mode` 进入坐标变换和运动学逆解。

底盘板到云台板：

1. `ChassisTask()` 计算底盘实际速度。
2. `application/chassis/chassis.c:1447-1453` 将底盘参考系速度转回云台参考系，写入 `real_vx / real_vy`。
3. `application/chassis/chassis.c:1502` 调用 `CANCommSend(chassis_can_comm, &chassis_feedback_data)`。
4. 底盘板 CANComm 配置为 `tx_id = 0x311`。
5. 云台板 CANComm 配置为 `rx_id = 0x311`。
6. `application/cmd/robot_cmd.c:672-674` 通过 `CANCommGet(cmd_can_comm)` 读取为 `chassis_fetch_data`。

## 13. 非动力学抽取边界建议

若后续要把“基础运动学 + 双板通信”从现有文件中拆出来，建议只抽以下内容：

- 舵向反馈更新：
  - `SteerAngleFeedUpdate()`

- 运动学逆解：
  - `Kinematics_Inverse_Calculate()`
  - `Steer_Motor_Kinematics_Nearest_Transposition()`

- 速度正解/估计中的非动力学部分：
  - 轮速与舵角投影得到 `Now_chassis_vx / Now_chassis_vy`
  - IMU Z 轴得到 `Now_chassis_wz`

- 角度归一化和云台-底盘夹角换算：
  - `NormalizeAngle180()`
  - `NormalizeAnglePI()`
  - `GetFollowOffsetError()`
  - `GetGimbalMoveTransformAngle()`
  - `GetYawRSOffsetAngle()`

- 双板通信边界：
  - 云台板 `RobotCMDInit()` 中的 `cmd_can_comm`
  - 云台板 `RobotCMDTask()` 中的 `CANCommGet()` / `CANCommSend()`
  - 底盘板 `ChassisInit()` 中的 `chassis_can_comm`
  - 底盘板 `ChassisTask()` 中的 `CANCommGet()` / `CANCommSend()`

不建议纳入本次“基础运动学 + 双板通信”抽取的内容：

- `Kinematics_Dynamics_Inverse_Calculate()`
- `Chassis_Power_Limit()`
- `PowerCtrl_Process()`
- 电容、电流功率拟合相关逻辑
