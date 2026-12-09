# Navigator 2026 哨兵 Seer/断头龙

大小 yaw 全向轮的哨兵，Developed by Martin 2026-2027。双 DJI Robomaster C 型开发板。

## 电路相关

- 底盘：4× 3508，can2
  - fl `0x204` / fr `0x201` / bl `0x203` / br `0x202`
- 大 yaw：GM6020，canbridge can1 id4 = `0x208`，正向安装，逆时针为正
- 小 yaw：GM6020，云台 can2 id2 = `0x206`，正向安装，逆时针为正
- pitch：GM6020，云台 can2 id6 = `0x20a`，侧向安装，抬头为正
- 拨弹：M2006，云台 can2 `0x203`，正向安装
- 摩擦轮：M3508 ×2，左 云台 can2 `0x202`，右 云台 can2 `0x201`

### 云台 IMU

can2，命令 `0x01`，反馈 `0x11`，1 Mbps。姿态顺序 yaw/pitch/roll（rad），超过 100 ms 无反馈即控制未就绪。DM 模块需预先自校准，固件不加热、不置零、不保存参数。约定 `pitch = -INS_angle[1]`、`yaw = INS_angle[0]`，更换安装位置需实测确认轴向。底盘仍用其板载 IMU。

IMU 正对安装：`INS_angle[0]` yaw，`INS_angle[1]` pitch，`INS_angle[2]` 未使用。

### 其他接口

- 底盘 UART6 / 云台 UART6：预留
- 底盘 UART1 / 云台 UART1：调试
- 云台 UART3：FS-i6X 的 SBUS 输出（独立底盘示例用底盘 UART3）
- 云台 UART：裁判系统串口（暂无）
- 云台 UART：图传串口（暂无）

## 程序指南

### FS-i6X（SBUS）

使用 `controller::I6x`，映射在 `remote_task.h/.cpp`。UART3 配置为 100000 baud、8E2，模拟量映射到 ±660。CH7～10 低值 = `Up`，高值 = `Down`，SwC 中值 = `Mid`；全上拨应打印 `Up Up Up Up`。Vr 最小位恒为 `-660`。

| 控件 | 通道 | 功能 |
| --- | --- | --- |
| 右摇杆 X/Y | CH1/2 | 底盘横移 / 前后 |
| 左摇杆 Y/X | CH3/4 | 云台 pitch / yaw 增量 |
| VrA | CH5 | 小陀螺转向：低中位逆时针，高中位顺时针，死区内停 |
| VrB | CH6 | 小陀螺速度：最低 0，中位 50%，最高最大 |
| SwA | CH7 | 上档停拨弹，下档单发（约 300 周期后连发） |
| SwB | CH8 | 上档停摩擦轮，下档开启 |
| SwC | CH9 | 上/手动跟随，中/手动小陀螺，下/自动（导航＋自瞄） |
| SwD | CH10 | 上档总使能，下档停用整车 |

默认全 Sw 上档、Vr 最小：INIT → MANUAL/FOLLOW，云台遥控，摩擦轮与拨弹停止。无 `HAS_MINIPC` 时下档 AUTO 不可用（显示 FAULT）。

### 状态机

命名：自瞄 `AUTOAIM`，导航 `AUTOPILOT`，整车 `AUTO` 表示两者同时。MiniPC 接口 `ReadAutoAim()` / `ReadAutopilot()`。

- 整车：`STOP / INIT / MANUAL / AUTO / FAULT`（Automata，判断顺序：停用→故障→正常）
- 底盘：`STOP / FOLLOW / SPIN / AUTOPILOT`
- 摩擦轮：`STOP / PREPARING / READY`，开启后固定等 500 ms
- 拨弹：`STOP / SINGLE / BURST`，需开关请求有效且 READY
- 云台：直接随整车——STOP/FAULT 停用，INIT 回中，MANUAL 遥控，AUTO 自瞄

INIT 仅云台回中，三关节距机械零点 < 0.05 rad（下 yaw 消整圈）即完成；底盘与发射保持停止。IMU 或云台电机掉线 → FAULT，恢复后重新 INIT；遥控器失联 → STOP。MANUAL/AUTO 切换不回中。容差在 `gimbal_define.h`。

AUTO 不自动开摩擦轮，仍需 SwB、SwA 与裁判许可及 `shoot_cmd`。导航、自瞄各自校验最近 300 ms 数据包与有限值，导航超时停车，自瞄超时保持最后目标并撤销自动发射。

### AUTO 导航坐标

`ROBOT_MOVE_SPEED` 的 `target_x/target_y` 为车体坐标（x 前、y 右），下位机交换轴映射为底盘 x 右、y 前：`chassis_vx = target_y`、`chassis_vy = target_x`，不再旋转。`target_turn` 独立控制旋转，顺时针为正，不叠加手动/跟随修正。`TARGET_ANGLE` 仅更新云台 yaw/pitch 目标。上位机若用地面坐标，需自行转换为车体坐标。

### MiniPC 姿态上传（0x0502）

`gimbal/CMakeLists.txt` 中 `DEFINES HAS_MINIPC` 启用。`minipc_task()` 每两次循环发一次，`0xA5` 帧头，数据区 17 字节，完整帧 26 字节。

| 偏移 | 字段 | 类型 | 来源 |
| --- | --- | --- | --- |
| 0 | `pitch` | float32 | `INS_angle[1]`，rad |
| 4 | `roll` | float32 | `INS_angle[2]`，rad |
| 8 | `upper_yaw` | float32 | `INS_angle[0]`，rad |
| 12 | `lower_yaw` | float32 | `GetTheta() - lower_yaw_offset_`，rad |
| 16 | `roboid` | uint8 | 裁判 `robot_id` |

Seer 使用专用 `MiniPCHostUSB`。

### MiniPC 裁判转发（0x0001、0x0201）

转发裁判系统最近缓存的完整数据区，重新封装为 `0xA5` 帧（不复制原帧序号/CRC）。

| 命令字 | 内容 | 数据区 | 完整帧 | 周期 |
| --- | --- | --- | --- | --- |
| `0x0001` | `game_status_t` | 11 字节 | 20 字节 | 约 1 Hz |
| `0x0201` | `game_robot_status_t` | 13 字节 | 22 字节 | 约 10 Hz |

`0x0201` 偏移 2 为 `remain_HP`（uint16），偏移 4 为 `max_HP`（uint16）。掉线后保留最后收到的数据。
