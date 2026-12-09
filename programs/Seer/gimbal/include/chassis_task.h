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
#include "DjiMotorBase.h"
#include "bsp_can.h"
#include "chassis_v2.h"
#include "cmsis_os2.h"
#include "gimbal_task.h"
#include "imu_task.h"
#include "main.h"
#include "public_port.h"
#include "referee_task.h"
#include "remote_task.h"
#include "utils.h"

#define CHASSIS_OS_DELAY 5

extern osThreadId_t chassisTaskHandle;
const osThreadAttr_t chassisTaskAttribute =
    {.name = "chassisTask",
     .attr_bits = osThreadDetached,
     .cb_mem = nullptr,
     .cb_size = 0,
     .stack_mem = nullptr,
     .stack_size = 512 * 4,
     .priority = (osPriority_t)osPriorityAboveNormal,
     .tz_module = 0,
     .reserved = 0};

void chassisTask(void* arg);

void init_chassis();

void kill_chassis();

// Fresh, valid measured feedback; clears state when unavailable.
bool get_chassis_feedback(control::chassis_state& state);

// Raw diagnostics retain fault flags that get_chassis_feedback deliberately rejects.
struct ChassisLinkStatus {
    bool initialized = false;
    bool heartbeat_online = false;
    uint32_t heartbeat_sequence = 0;  // 0x81：底盘心跳序号，未接收或超时清零
    uint32_t chassis_uptime_ms = 0;   // 0x81：底盘开机时间，未接收或超时清零
    bool feedback_fresh = false;
    control::chassis_state feedback{};
    uint8_t motors_online = 0;
    uint8_t status_flags = 0;
};

ChassisLinkStatus get_chassis_link_status();

extern float chassis_vx;
extern float chassis_vy;
extern float chassis_vt;

extern bool chassis_boost_flag;

const float chassis_vx_max = 660.0f;
const float chassis_vy_max = 660.0f;
const float chassis_vz_max = 660.0f;
