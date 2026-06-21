# basic_framework-master 过洞状态机 + 图传遥控器 + 云台位置控制工单

## 0. 目标和参考路径

目标工程：`C:\Users\qianc\Desktop\basic_framework-master`

参考云台代码：`C:\Users\qianc\Desktop\RM_YunQian_half-wheel-infantry_new-gimbal(scj)`

参考底盘代码：`C:\Users\qianc\Desktop\RM_YunQian_half-wheel-infantry_new-scj(likong)`

本工单目标：在 `C:\Users\qianc\Desktop\basic_framework-master` 中保留实际硬件不变，迁移三块最小必要功能：

1. 过洞状态机。
2. 图传遥控器输入链路。
3. 云台 yaw/pitch 位置目标控制。

不做：视觉自瞄、射击完整链路、UI 绘制、裁判系统完整数据链、完整功率控制、LQR、完整 `axis` 控制框架、复杂前馈/耦合补偿。

## 1. 硬件和模块边界

硬件不变，不排除已有电机模块。

云台硬件按 `C:\Users\qianc\Desktop\RM_YunQian_half-wheel-infantry_new-gimbal(scj)\application\gimbal\gimbal.c`：

- yaw：`RS05`，`hcan1`，`tx_id = 1`，`rx_id = 0xfd`
- pitch_down：`DM4310`，`hcan2`，`tx_id = 1`，`rx_id = 0x11`
- pitch_up：`DM4310`，`hcan2`，`tx_id = 2`，`rx_id = 0x12`

底盘硬件按 `C:\Users\qianc\Desktop\RM_YunQian_half-wheel-infantry_new-scj(likong)\application\chassis\chassis.c`：

- 舵向：DJI 电机
- 轮向：LK 电机
- 云台-底盘夹角：底盘侧通过 RS yaw 反馈读取

优先只改 `C:\Users\qianc\Desktop\basic_framework-master\application`。如果图传模块或 DM4310 位置控制必须补 `C:\Users\qianc\Desktop\basic_framework-master\modules`，先列出改动原因给你判断。

## 2. 需要迁移的模块/文件

### 2.1 application 层

- `C:\Users\qianc\Desktop\basic_framework-master\application\robot_def.h`
- `C:\Users\qianc\Desktop\basic_framework-master\application\cmd\robot_cmd.c`
- `C:\Users\qianc\Desktop\basic_framework-master\application\gimbal\gimbal.c`
- `C:\Users\qianc\Desktop\basic_framework-master\application\chassis\chassis.c`

### 2.2 图传模块

参考来源：

- `C:\Users\qianc\Desktop\RM_YunQian_half-wheel-infantry_new-gimbal(scj)\modules\referee\imageRoad.h`
- `C:\Users\qianc\Desktop\RM_YunQian_half-wheel-infantry_new-gimbal(scj)\modules\referee\imageRoad.c`

目标工程中若已有 `C:\Users\qianc\Desktop\basic_framework-master\modules\referee\imageRoad.*`，优先复用；没有或接口不一致时，先询问是否迁移模块。

## 3. 最小共享数据结构

目标文件：`C:\Users\qianc\Desktop\basic_framework-master\application\robot_def.h`

### 3.1 云台命令 `Gimbal_Ctrl_Cmd_s`

需要字段：

- `float yaw_ref`：yaw 位置目标。
- `float pitch_ref`：总体 pitch 位置目标。
- `float pitch_down_ref`：下 pitch 位置目标。
- `gimbal_mode_e gimbal_mode`
- `hole_passing_mode_e hole_passing_mode`
- `uint8_t pitch_control_enabled`
- `uint8_t follow_complete_flag`
- `uint8_t reset_seq`：可选，用于复位。

不迁移字段：速度/加速度前馈、视觉直接导数、复杂轨迹整形字段，除非编译依赖必须保留。

### 3.2 底盘命令 `Chassis_Ctrl_Cmd_s`

需要字段：

- `int16_t vx`
- `int16_t vy`
- `chassis_mode_e chassis_mode`
- `uint8_t hole_passing_mode`

### 3.3 底盘反馈 `Chassis_Upload_Data_s`

需要字段：

- `uint8_t follow_complete_flag`
- `int8_t real_vx`
- `int8_t real_vy`

`follow_complete_flag` 是过洞状态机进入收腿阶段的关键条件。

## 4. 图传遥控器链路

目标文件：`C:\Users\qianc\Desktop\basic_framework-master\application\cmd\robot_cmd.c`

参考：`C:\Users\qianc\Desktop\RM_YunQian_half-wheel-infantry_new-gimbal(scj)\application\cmd\robot_cmd.c`

### 4.1 初始化

在 `RobotCMDInit()` 中保留：

- `imageRoad_rc = ImageRoadTaskInit(&huart1)`
- `gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s))`
- `gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s))`
- 双板 CANComm：云台 `tx_id = 0x312`，`rx_id = 0x311`

图传模块需要提供：

- `ImageRoadTaskInit(UART_HandleTypeDef *imageRoad_usart_handle)`
- `ImageRoadIsOnline(void)`
- `ImageRoad_RC_t`

### 4.2 图传数据字段

来自 `ImageRoad_RC_t`：

- `rc.rocker_l_`
- `rc.rocker_l1`
- `rc.rocker_r_`
- `rc.rocker_r1`
- `rc.wheel`
- `rc.mode_sw`
- `rc.pause`
- `rc.fn_l`
- `rc.fn_r`
- `rc.trigger`
- `mouse.x / mouse.y / press_l / press_r`
- `key[...] / key_count[...]`

本工单第一阶段只使用：

- `mode_sw`
- `rocker_l_ / rocker_l1`
- `rocker_r_ / rocker_r1`
- `pause`
- `trigger`
- `fn_l`
- `fn_r`

### 4.3 `mode_sw` 分流

在 `RobotCMDTask()` 中：

- `ImageRoadIsOnline() && mode_sw == 1`：图传遥控器控制。
- `ImageRoadIsOnline() && mode_sw == 0`：保持切到 0 前最后一次有效状态。
- `ImageRoadIsOnline() && mode_sw == 2`：图传键鼠模式。第一阶段可先不实现完整键鼠，仅保留入口或直接复用图传遥控器控制。
- 图传掉线且存在保持状态：保持最后一次有效 gimbal/chassis/hole/pitch_enable 状态，同时 `vx = 0`、`vy = 0`。
- 图传掉线且没有保持状态：普通 DBUS 遥控器接管。

### 4.4 图传遥控器控制内容

`mode_sw == 1` 时：

- 右摇杆：生成 `chassis_cmd_send.vx / vy`。
- 左摇杆：生成 `gimbal_cmd_send.yaw_ref / pitch_ref` 位置目标累加。
- `pause`：切换小陀螺状态，可映射到 `CHASSIS_ROTATE + GIMBAL_GYRO_MODE`。
- `trigger`：急停。
- `fn_l`：可作为复位触发。
- `fn_r`：建议作为过洞开关或预留；若你已有习惯，以你的习惯为准。

不迁移第一阶段射击/摩擦轮拨轮逻辑。

### 4.5 mode_sw == 0 保持逻辑

需要保存以下最后有效状态：

- `image_mode0_hold_gimbal_mode`
- `image_mode0_hold_chassis_mode`
- `image_mode0_hold_hole_passing_mode`
- `image_mode0_hold_pitch_control_enabled`
- 最后一次 yaw/pitch/pitch_down 目标

`mode_sw == 0` 时，不重新计算摇杆，不强制收腿/展开，只保持切到 0 前的状态。

## 5. 过洞状态机

目标文件：`C:\Users\qianc\Desktop\basic_framework-master\application\cmd\robot_cmd.c`

参考函数：`C:\Users\qianc\Desktop\RM_YunQian_half-wheel-infantry_new-gimbal(scj)\application\cmd\robot_cmd.c` 中：

- `ResetHolePassingControlState()`
- `InitializeHolePassingEntry()`
- `InitializeHolePassingExit()`
- `HolePassingRedeployReady()`
- `HandleHolePassingControl()`

### 5.1 状态枚举

建议保留以下状态：

- `HOLE_CTRL_IDLE`
- `HOLE_CTRL_WAIT_FOLLOW`
- `HOLE_CTRL_RETRACT_KEEP_LEVEL`
- `HOLE_CTRL_PITCH_DISABLED_HOLD`
- `HOLE_CTRL_EXIT_REDEPLOY`

### 5.2 状态流转

进入过洞：

1. `HOLE_CTRL_IDLE -> HOLE_CTRL_WAIT_FOLLOW`
2. 记录进入时：
   - `hole_entry_pitch_down_angle_deg`
   - `hole_entry_pitch_ref_deg`
   - `hole_pitch_disable_threshold_deg`
3. 等待 `follow_complete_flag == 1`
4. 进入 `HOLE_CTRL_RETRACT_KEEP_LEVEL`
5. `pitch_ref = 0.0f`
6. `pitch_down_ref` 按步进收向 `0.0f`
7. 当 `pitch_down_angle <= hole_pitch_disable_threshold_deg`，进入 `HOLE_CTRL_PITCH_DISABLED_HOLD`
8. `pitch_control_enabled = 0`

退出过洞：

1. 进入 `HOLE_CTRL_EXIT_REDEPLOY`
2. `pitch_control_enabled = 1`
3. `pitch_down_ref` 按步进回到 `PITCH_PRESET_DOWN_CMD`
4. `pitch_ref = PITCH_PRESET_REF_CMD`
5. `HolePassingRedeployReady()` 后回到 `HOLE_CTRL_IDLE`

急停或 `GIMBAL_ZERO_FORCE`：

- 调用 `ResetHolePassingControlState()`。

`mode_sw == 0` 保持：

- 不推进过洞状态机。
- 保持切到 0 前 pitch 机构状态。

### 5.3 过洞触发来源

需要支持两种来源：

- 普通遥控器：左开关进入过洞控制入口，右开关中位触发 `HOLE_PASSING_ON`。
- 图传遥控器：建议用 `fn_r` 或 `pause` 之一切换 `HOLE_PASSING_ON/OFF`，具体键位由你确认。

## 6. 云台位置输出

目标文件：`C:\Users\qianc\Desktop\basic_framework-master\application\gimbal\gimbal.c`

云台只消费位置目标和状态：

- `yaw_ref`
- `pitch_ref`
- `pitch_down_ref`
- `pitch_control_enabled`
- `gimbal_mode`
- `hole_passing_mode`

`GIMBAL_ZERO_FORCE`：停止 yaw、pitch_down、pitch_up。

`GIMBAL_GYRO_MODE / GIMBAL_FREE_MODE`：

- yaw 按 `yaw_ref`。
- pitch_down 按 `pitch_down_ref`。
- pitch_up 由 `pitch_ref` 映射到上 pitch 位置目标。
- `pitch_control_enabled == 0` 时，pitch_down/pitch_up 停止或零输出，yaw 可继续位置控制。

需要你判断：

- DM4310 是否已有可用位置目标接口；没有的话是否允许补最小位置接口。
- `PITCH_PRESET_DOWN_CMD` 实际展开角。
- `PITCH_PRESET_REF_CMD` 普通 pitch 角。
- `HOLE_PITCH_DISABLE_RATIO`。
- `pitch_ref` 上下限。

## 7. 双板通信

保持方向：

- 云台发到底盘：`tx_id = 0x312`
- 云台接收底盘：`rx_id = 0x311`
- 底盘发到云台：`tx_id = 0x311`
- 底盘接收云台：`rx_id = 0x312`

云台发送到底盘最小字段：

- `vx`
- `vy`
- `chassis_mode`
- `hole_passing_mode`

底盘回传云台最小字段：

- `follow_complete_flag`
- `real_vx`
- `real_vy`

## 8. 第一阶段验收

- 图传遥控器 `mode_sw == 1` 时，右摇杆能发送底盘 `vx/vy`。
- 图传遥控器 `mode_sw == 1` 时，左摇杆能发送 yaw/pitch 位置目标。
- 图传遥控器 `trigger` 能急停。
- `mode_sw == 0` 能保持切换前状态，不强制收腿/展开。
- 图传掉线后，有保持状态时进入保持并清零 `vx/vy`。
- 普通遥控器仍可在图传离线时接管。
- 过洞进入后等待 `follow_complete_flag`，再收 `pitch_down`。
- 收到阈值后 `pitch_control_enabled = 0`。
- 退出过洞后 `pitch_down_ref` 回展开角，`pitch_ref` 回普通角。
- CANComm 方向正确：`0x312` 云台发底盘，`0x311` 底盘发云台。

## 9. 明确不做

第一阶段不做：

- 视觉自瞄。
- 射击控制。
- UI 绘制。
- 裁判系统完整数据链。
- 完整功率控制。
- LQR。
- 完整 `axis` 控制框架。
- 复杂前馈/耦合补偿。
