/*###########################################################
 # Copyright (c) 2023-2024. BNU-HKBU UIC RoboMaster         #
 #                                                          #
 # This program is free software: you can redistribute it   #
 # and/or modify it under the terms of the GNU General      #
 # Public License as published by the Free Software         #
 # Foundation, either version 3 of the License, or (at      #
 # your option) any later version.                          #
 #                                                          #
 # This program is distributed in the hope that it will be  #
 # useful, but WITHOUT ANY WARRANTY; without even           #
 # the implied warranty of MERCHANTABILITY or FITNESS       #
 # FOR A PARTICULAR PURPOSE.  See the GNU General           #
 # Public License for more details.                         #
 #                                                          #
 # You should have received a copy of the GNU General       #
 # Public License along with this program.  If not, see     #
 # <https://www.gnu.org/licenses/>.                         #
 ###########################################################*/

#pragma once
#include <cstdint>
#include "cmsis_os2.h"
#include "sbus.h"

#define REMOTE_OS_DELAY 1

namespace thanos {
    constexpr float kRecenterTolerance = 0.05f;  // 云台初始化完成的关节角误差，rad
    constexpr uint32_t kInitDurationMs = 5000;   // INIT 持续回中的时长，超时即允许离开
}  // namespace thanos

namespace controller {
    struct RefereeRcFrame;
}

extern controller::I6x* sbus;

// 当前遥控接收器在线状态，供不同遥控实现统一查询
bool remote_online();

// SBUS 在串口中断中更新，读取帧时保留现有的中断保护；返回 false 表示输入不可用。
bool read_sbus(controller::I6xState& state);

// 直接读取现有 VT13 接收器；返回 false 表示输入不可用。
bool read_refereerc(controller::RefereeRcFrame& state);

extern bool turbo_shoot;

// 整车：停用 / 初始化回中 / 手动 / 自动（导航 + 自瞄）/ 故障。
enum class RobotMode { STOP, INIT, MANUAL, AUTO, FAULT };
// 底盘：停止 / 跟随 / 小陀螺 / 导航，由整车模式和操作请求派生。
enum class ChassisMode { STOP, FOLLOW, SPIN, AUTOPILOT };
// 摩擦轮：停止 / 加速等待 / 就绪，由 shoot_task 更新。
enum class FrictionMode { STOP, PREPARING, READY };
// 拨弹：停止 / 单发 / 连发。
enum class ShootMode { STOP, SINGLE, BURST };

// i6X 映射：右摇杆 CH1/2 底盘平移，左摇杆 CH3/4 云台 pitch/yaw，
// SwA 拨弹、SwB 摩擦轮、SwC 模式、SwD 总使能；VrA 锁止、VrB 控制底盘抬升。
struct RobotState {
    RobotMode mode = RobotMode::STOP;
    ChassisMode chassis = ChassisMode::STOP;
    bool friction_requested = false;  // remote 输出开关请求，shoot_task 执行
    FrictionMode friction = FrictionMode::STOP;
    ShootMode shoot = ShootMode::STOP;
    // 整车模式变化时递增，其他任务即使漏读切换当周期，也能发现模式已经变化。
    uint32_t control_epoch = 0;
    // 每次进入单发时递增，发射任务用序号识别新请求，避免重复执行同一次单发。
    uint32_t single_shot_sequence = 0;
};

// remoteTask 更新控制请求；shootTask 只更新 friction 执行状态。
extern RobotState robot;
void UpdateRobotState();
inline bool robot_running(const RobotState& state) {
    return state.mode == RobotMode::MANUAL || state.mode == RobotMode::AUTO;
}

inline const char* robot_mode_str(RobotMode mode) {
    switch (mode) {
        case RobotMode::STOP:
            return "STOP";
        case RobotMode::INIT:
            return "INIT";
        case RobotMode::MANUAL:
            return "MANUAL";
        case RobotMode::AUTO:
            return "AUTO";
        case RobotMode::FAULT:
            return "FAULT";
    }
    return "UNKNOWN";
}
inline const char* chassis_mode_str(ChassisMode mode) {
    switch (mode) {
        case ChassisMode::STOP:
            return "STOP";
        case ChassisMode::FOLLOW:
            return "FOLLOW";
        case ChassisMode::SPIN:
            return "SPIN";
        case ChassisMode::AUTOPILOT:
            return "AUTOPILOT";
    }
    return "UNKNOWN";
}
inline const char* friction_mode_str(FrictionMode mode) {
    switch (mode) {
        case FrictionMode::STOP:
            return "STOP";
        case FrictionMode::PREPARING:
            return "PREPARING";
        case FrictionMode::READY:
            return "READY";
    }
    return "UNKNOWN";
}
inline const char* shoot_mode_str(ShootMode mode) {
    switch (mode) {
        case ShootMode::STOP:
            return "STOP";
        case ShootMode::SINGLE:
            return "SINGLE";
        case ShootMode::BURST:
            return "BURST";
    }
    return "UNKNOWN";
}

extern osThreadId_t remoteTaskHandle;
const osThreadAttr_t remoteTaskAttribute =
    {.name = "remoteTask",
     .attr_bits = osThreadDetached,
     .cb_mem = nullptr,
     .cb_size = 0,
     .stack_mem = nullptr,
     .stack_size = 512 * 4,
     .priority = (osPriority_t)osPriorityHigh7,
     .tz_module = 0,
     .reserved = 0};

void remoteTask(void* arg);

void init_remote();
