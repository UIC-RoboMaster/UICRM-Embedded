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
#include <cmath>

#include "bsp_thread.h"
#include "bsp_uart.h"
#include "chassis_task.h"
#include "gimbal_task.h"
#include "protocol.h"
#include "referee_task.h"

bsp::VirtualUSB* minipc_usb = nullptr;
seer::MiniPCHostUSB* minipc = nullptr;

bsp::Thread* minipc_thread = nullptr;

bool seer::MiniPCHostUSB::ProcessDataRx(int cmd_id, const uint8_t* data, int length) {
    if (cmd_id == communication::GIMBAL_CURRENT_STATUS) {
        if (length != static_cast<int>(sizeof(imu_status)))
            return false;
        std::memcpy(&imu_status, data, sizeof(imu_status));
        return true;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool accepted = communication::HostUSB::ProcessDataRx(cmd_id, data, length);
    if (accepted && cmd_id == communication::ROBOT_MOVE_SPEED) {
        autopilot_rx_ms_ = HAL_GetTick();
        autopilot_received_ = true;
    } else if (accepted && cmd_id == communication::TARGET_ANGLE) {
        autoaim_rx_ms_ = HAL_GetTick();
        autoaim_received_ = true;
    }
    __set_PRIMASK(primask);
    return accepted;
}

bool seer::MiniPCHostUSB::ReadAutopilot(communication::robot_move_t& command) const {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    command = robot_move;
    const bool fresh = autopilot_received_ && HAL_GetTick() - autopilot_rx_ms_ <= kMiniPCCommandTimeoutMs;
    __set_PRIMASK(primask);
    return fresh && std::isfinite(command.target_x) && std::isfinite(command.target_y) &&
           std::isfinite(command.target_turn);
}

bool seer::MiniPCHostUSB::ReadAutoAim(communication::target_angle_t& command) const {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    command = target_angle;
    const bool fresh = autoaim_received_ && HAL_GetTick() - autoaim_rx_ms_ <= kMiniPCCommandTimeoutMs;
    __set_PRIMASK(primask);
    return fresh && std::isfinite(command.target_pitch) && std::isfinite(command.target_yaw) &&
           std::fabs(command.target_pitch) <= PI / 2 && std::fabs(command.target_yaw) <= PI;
}

void seer::MiniPCHostUSB::InvalidateControl() {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    autopilot_received_ = false;
    autoaim_received_ = false;
    __set_PRIMASK(primask);
}

int seer::MiniPCHostUSB::ProcessDataTx(int cmd_id, uint8_t* data) {
    if (cmd_id == communication::GAME_STATUS) {
        std::memcpy(data, &game_status, sizeof(game_status));
        return sizeof(game_status);
    }
    if (cmd_id == communication::GAME_ROBOT_STATUS) {
        std::memcpy(data, &game_robot_status, sizeof(game_robot_status));
        return sizeof(game_robot_status);
    }
    if (cmd_id == communication::GIMBAL_CURRENT_STATUS) {
        std::memcpy(data, &imu_status, sizeof(imu_status));
        return sizeof(imu_status);
    }
    return communication::HostUSB::ProcessDataTx(cmd_id, data);
}

const osThreadAttr_t minipc_thread_attr_ =
    {.name = "MiniPCTask",
     .attr_bits = osThreadDetached,
     .cb_mem = nullptr,
     .cb_size = 0,
     .stack_mem = nullptr,
     .stack_size = 256 * 4,
     .priority = (osPriority_t)osPriorityHigh,
     .tz_module = 0,
     .reserved = 0};

void minipc_task(void* args);

const bsp::thread_init_t thread_init = {
    .func = minipc_task,
    .args = nullptr,
    .attr = minipc_thread_attr_,
};

void init_minipc() {
    minipc_usb = new bsp::VirtualUSB();
    minipc = new seer::MiniPCHostUSB(minipc_usb, 300, 300);

    // Start mini pc thread
    minipc_thread = new bsp::Thread(thread_init);
    minipc_thread->Start();
}

void minipc_task(void* args) {
    UNUSED(args);
    // MiniPC initialization precedes gimbal initialization.
    while (lower_yaw_motor == nullptr || gimbal_param == nullptr) {
        osDelay(1);
    }
    uint16_t i = 0;
    while (true) {
        const RobotState state = robot;
        i++;
        if (i % 2 == 0) {
            minipc->imu_status.pitch = dm_imu->INS_angle[1];
            minipc->imu_status.roll = dm_imu->INS_angle[2];
            minipc->imu_status.upper_yaw = dm_imu->INS_angle[0];
            minipc->imu_status.lower_yaw = lower_yaw_motor->GetTheta() - gimbal_param->lower_yaw_offset_;
            minipc->imu_status.roboid = referee->game_robot_status.robot_id;
            minipc->Transmit(communication::GIMBAL_CURRENT_STATUS);
        }
        if (i % 10 == 0) {
            minipc->chassis_current_status.chassis_enabled = robot_running(state) && state.chassis != ChassisMode::STOP;
            minipc->chassis_current_status.speed_x = chassis_vx;
            minipc->chassis_current_status.speed_y = chassis_vy;
            minipc->chassis_current_status.speed_turn = chassis_vt;
            minipc->Transmit(communication::CHASSIS_CURRENT_STATUS);
        }
        if (i % 20 == 0) {
            minipc->autoaim_enable.autoaim_enabled = state.mode == RobotMode::AUTO;
            minipc->Transmit(communication::AUTOAIM_ENABLE);
        }
        if (i % 100 == 0) {
            // 0x0201: upload the complete referee payload, including remain_HP/max_HP, at 10 Hz.
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            std::memcpy(&minipc->game_robot_status, &referee->game_robot_status,
                        sizeof(minipc->game_robot_status));
            __set_PRIMASK(primask);
            minipc->Transmit(communication::GAME_ROBOT_STATUS);
        }

        if (i == 1000) {
            // 0x0001: upload the complete referee game status at 1 Hz.
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            std::memcpy(&minipc->game_status, &referee->game_status, sizeof(minipc->game_status));
            __set_PRIMASK(primask);
            minipc->Transmit(communication::GAME_STATUS);
            // Secend event
            minipc->robot_status_upload.robot_id = referee->game_robot_status.robot_id;
            minipc->robot_status_upload.vision_reset = 0;
            minipc->robot_status_upload.location_data[0] = 0;
            minipc->robot_status_upload.location_data[1] = 0;
            // 临时自瞄测试：固定上传未阵亡；恢复时删除下一行并取消下面两行注释。
            minipc->robot_status_upload.is_killed = 0;
            // minipc->robot_status_upload.is_killed = (referee->game_robot_status.remain_HP == 0);
            // minipc->robot_status_upload.is_killed |= !robot_running(state);
            // AUTO stays advertised while waiting for fresh autopilot commands.
            switch (state.mode == RobotMode::AUTO ? ChassisMode::AUTOPILOT : state.chassis) {
                case ChassisMode::FOLLOW:
                    minipc->robot_status_upload.robot_mode = 1;
                    break;
                case ChassisMode::SPIN:
                    minipc->robot_status_upload.robot_mode = 2;
                    break;
                case ChassisMode::AUTOPILOT:
                    minipc->robot_status_upload.robot_mode = 5;
                    break;
                default:
                    minipc->robot_status_upload.robot_mode = 0;
                    break;
            }
            switch (state.friction) {
                case FrictionMode::READY:
                    minipc->robot_status_upload.robot_fric_mode = 1;
                    break;
                default:
                    minipc->robot_status_upload.robot_fric_mode = 0;
                    break;
            }
            switch (state.shoot) {
                case ShootMode::SINGLE:
                    // 单发状态未必会更新，并且未来可能会直接全部突突突取消单发模式
                    minipc->robot_status_upload.robot_shoot_mode = 1;
                    break;
                case ShootMode::BURST:
                    minipc->robot_status_upload.robot_shoot_mode = 2;
                    break;
                default:
                    minipc->robot_status_upload.robot_shoot_mode = 0;
                    break;
            }
            minipc->robot_status_upload.supercapacitor_enabled = 0;
            minipc->robot_status_upload.robot_module_online = 0xff;
            minipc->robot_status_upload.is_double_gimbal = 0;
            minipc->Transmit(communication::ROBOT_STATUS_UPLOAD);
            i = 0;
        }
        osDelay(1);
    }
}

#endif  // HAS_MINIPC
