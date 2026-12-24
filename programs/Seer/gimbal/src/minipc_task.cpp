/*###########################################################
 # Copyright (c) 2024. BNU-HKBU UIC RoboMaster              #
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

#ifdef HAS_MINIPC

#include "minipc_task.h"

#include <cstring>

#include "bsp_os.h"
#include "bsp_usb.h"
#include "chassis_task.h"
#include "gimbal_task.h"
#include "referee_task.h"
#include "shoot_task.h"

bsp::VirtualUSB* minipc_usb = nullptr;
host::ByteLink* minipc_link = nullptr;
host::Host* minipc = nullptr;

osThreadId_t minipcTaskHandle;

bool read_autopilot(host::host_navigation_cmd_t& command) {
    if (minipc == nullptr || !minipc->NavigationValid())
        return false;
    command = minipc->navigation;
    return true;
}

bool read_autoaim(host::host_aim_cmd_t& command) {
    if (minipc == nullptr || !minipc->AimValid())
        return false;
    command = minipc->aim;
    return fabsf(command.pitch) <= PI / 2 && fabsf(command.yaw) <= PI;// 角度合法判断
}

void init_minipc() {
    minipc_usb = new bsp::VirtualUSB();
    minipc_usb->SetupRx(1024);
    minipc_usb->SetupTx(1024);
    minipc_link = new host::UsbLink(minipc_usb);
    minipc = new host::Host(*minipc_link);
    // 静态构型信息初始化
    minipc->version.host_version = host::HOST_PROTOCOL_VERSION;
    minipc->version.referee_season = REFEREE_SEASON;
    minipc->version.robot_type = 7;    // 7 为哨兵
    minipc->version.chassis_type = 2;  // 2 为 omni 全向轮
    minipc->version.gimbal_type = 2;   // 2 为 gimbal_DoubleYaw 大小 yaw

    // 将 host 挂接为裁判系统原始帧转发下游
    if (referee_comm != nullptr) {
        referee_comm->SetForwardSink(minipc);
    }
}

void minipcTask(void* arg) {
    UNUSED(arg);
    // 等待云台初始化完成
    while (lower_yaw_motor == nullptr || gimbal_param == nullptr) {
        osDelay(1);
    }

    while (true) {
        const uint32_t now = HAL_GetTick();
        const RobotState state = robot;
        // 1. 0x0500 版本与运行时间 (1Hz 由 Host::Pump 内部调度发出)
        minipc->version.uptime_ms = now;

        // 2. 0x0503 云台姿态与自瞄使能 (500Hz)
        minipc->gimbal_status.gimbal_enable = robot_running(state) && dm_imu->EulerReady();
        minipc->gimbal_status.autoaim_enabled = state.mode == RobotMode::AUTO;
        minipc->gimbal_status.pitch_angle = dm_imu->INS_angle[1];
        minipc->gimbal_status.yaw_angle = dm_imu->INS_angle[0];
        minipc->gimbal_status.roll_angle = dm_imu->INS_angle[2];
        minipc->gimbal_status.upper_yaw_angle = gimbal->getUpperYawByMotor();
        minipc->gimbal_status.fold_yaw_angle = 0.0f;

        // 3. 0x0502 底盘状态 (100Hz)
        control::chassis_state chassis_fb{};
        const bool chassis_fb_valid = get_chassis_feedback(chassis_fb);
        minipc->chassis_status.chassis_enabled = robot_running(state) && state.chassis != ChassisMode::STOP;
        minipc->chassis_status.speed_x = chassis_fb_valid ? chassis_fb.feedback_vx : 0.0f;
        minipc->chassis_status.speed_y = chassis_fb_valid ? chassis_fb.feedback_vy : 0.0f;
        minipc->chassis_status.speed_turn = chassis_fb_valid ? chassis_fb.feedback_vt : 0.0f;
        minipc->chassis_status.feedback_angle =
            wrapc<float>(gimbal->getUpperYawByMotor() + gimbal->getLowerYawByMotor(), -PI, PI);

        // 4. 0x0504 发射状态 (50Hz)
        minipc->shoot_status.shoot_enable = robot_running(state);
        minipc->shoot_status.fric_state =
            (state.friction == FrictionMode::READY) ? 2 : (state.friction == FrictionMode::PREPARING ? 1 : 0);
        minipc->shoot_status.load_state = jam_notify_flags ? 2 : (state.shoot != ShootMode::STOP ? 1 : 0);
        // shot_count 记录实际发射脉冲数
        minipc->shoot_status.shot_count = static_cast<uint16_t>(state.single_shot_sequence);

        // 5. 0x0501 机器人状态汇总 (1Hz)
        uint8_t enable_bits = 0;
        if (state.chassis != ChassisMode::STOP)
            enable_bits |= (1 << 0);
        if (robot_running(state))
            enable_bits |= (1 << 1);
        if (state.friction == FrictionMode::READY)
            enable_bits |= (1 << 2);
        minipc->robot_status.enable = enable_bits;

        controller::I6xState rc_state_placeholder{};
        minipc->robot_status.controller_online = read_sbus(rc_state_placeholder) ? 1 : 0;
        switch (state.mode == RobotMode::AUTO ? ChassisMode::AUTOPILOT : state.chassis) {
            case ChassisMode::FOLLOW:
                minipc->robot_status.robot_mode = 1;
                break;
            case ChassisMode::SPIN:
                minipc->robot_status.robot_mode = 2;
                break;
            case ChassisMode::AUTOPILOT:
                minipc->robot_status.robot_mode = 3;
                break;
            default:
                minipc->robot_status.robot_mode = 0;
                break;
        }
        minipc->robot_status.fric_mode =
            (state.friction == FrictionMode::READY) ? 2 : (state.friction == FrictionMode::PREPARING ? 1 : 0);
        switch (state.shoot) {
            case ShootMode::SINGLE:
                minipc->robot_status.shoot_mode = 1;
                break;
            case ShootMode::BURST:
                minipc->robot_status.shoot_mode = 2;
                break;
            default:
                minipc->robot_status.shoot_mode = 0;
                break;
        }
        uint8_t module_online_bits = 0;
        if (dm_imu != nullptr && dm_imu->EulerReady())
            module_online_bits |= (1 << 3);
        if (referee_comm != nullptr && referee_comm->IsOnline())
            module_online_bits |= (1 << 4);
        minipc->robot_status.module_online = module_online_bits;

        // 执行统一发送调度及转发队列排空
        minipc->Pump(now);

        osDelay(1);
    }
}

#endif  // HAS_MINIPC
