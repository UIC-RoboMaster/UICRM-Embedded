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

#pragma once
#include <cstdint>
#include "cmsis_os2.h"
#include "host.h"
#include "host_protocol.h"
#include "main.h"

extern host::ByteLink* minipc_link;
extern host::Host* minipc;

// 导航指令仍在超时窗口内时读出。非有限速度已在 Host 收包时丢弃。
bool read_autopilot(host::host_navigation_cmd_t& command);
// 自瞄指令仍在超时窗口内，且 pitch、yaw 为合法弧度时读出。
bool read_autoaim(host::host_aim_cmd_t& command);

void init_minipc();

extern osThreadId_t minipcTaskHandle;
const osThreadAttr_t minipcTaskAttribute =
    {.name = "minipcTask",
     .attr_bits = osThreadDetached,
     .cb_mem = nullptr,
     .cb_size = 0,
     .stack_mem = nullptr,
     .stack_size = 512 * 4,
     .priority = (osPriority_t)osPriorityHigh,
     .tz_module = 0,
     .reserved = 0};

void minipcTask(void* arg);
