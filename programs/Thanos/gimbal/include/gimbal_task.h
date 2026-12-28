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
 # useful, but WITHOUT ANY WARRANTY; without even the       #
 # implied warranty of MERCHANTABILITY or FITNESS FOR A     #
 # PARTICULAR PURPOSE.  See the GNU General Public License  #
 # for more details.                                        #
 #                                                          #
 # You should have received a copy of the GNU General       #
 # Public License along with this program.  If not, see     #
 # <https://www.gnu.org/licenses/>.                         #
 ###########################################################*/

#pragma once
#include <cmath>

#include "DmMotorBase.h"
#include "bsp_can.h"
#include "buzzer_songs.h"
#include "buzzer_task.h"
#include "cmsis_os2.h"
#include "gimbal_data.h"
#include "main.h"
#include "public_port.h"
#include "remote_task.h"
#include "user_define.h"
#include "utils.h"

extern osThreadId_t gimbalTaskHandle;
const osThreadAttr_t gimbalTaskAttribute =
    {.name = "gimbalTask",
     .attr_bits = osThreadDetached,
     .cb_mem = nullptr,
     .cb_size = 0,
     .stack_mem = nullptr,
     .stack_size = 512 * 4,
     .priority = (osPriority_t)osPriorityHigh,
     .tz_module = 0,
     .reserved = 0};

/**
 * @brief 云台任务入口 / Gimbal task entry
 * @param arg 未使用 / unused
 */
void gimbalTask(void* arg);

/**
 * @brief 初始化 Pitch、Yaw 与锁止电机 / Initialize pitch, yaw and lock motors
 */
void init_gimbal();

extern driver::DMMotor4310* pitch_motor;
extern driver::DMMotor4310* yaw_motor;
extern control::Gimbal* gimbal;
extern control::gimbal_data_t* gimbal_param;
