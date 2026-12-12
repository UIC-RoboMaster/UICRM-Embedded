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
#include "DmMotorBase.h"
#include "bsp_can.h"
#include "buzzer_songs.h"
#include "buzzer_task.h"
#include "cmsis_os2.h"
#include "gimbal.h"
#include "gimbal_data.h"
#include "imu_task.h"
#include "main.h"
#include "public_port.h"
#include "remote_task.h"
#include "shoot_task.h"
#include "user_define.h"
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

void gimbalTask(void* arg);
extern control::Gimbal* gimbal;
extern driver::DMMotor4310* pitch_motor;
extern driver::DMMotor4310* yaw_motor;

/**
 * @brief 云台装配状态：炮管会改变云台重量，两种状态各用一套电机 PID 参数
 */
enum class GimbalLoadState {
    WithoutBarrel = 0,  ///< 未装炮管
    WithBarrel = 1,     ///< 已装炮管
};

/**
 * @brief 热切换云台装配状态，立即下发对应的一套电机 PID 参数
 * @note 可在运行中由任意任务调用；传入当前状态不会重复下发
 */
void gimbalSetLoadState(GimbalLoadState state);

/** @brief 查询当前装配状态 */
GimbalLoadState gimbalGetLoadState();

extern control::gimbal_data_t* gimbal_param;
extern float pitch_diff, yaw_diff;
extern float pitch_curr, yaw_curr;
extern float pitch_target, yaw_target;
void init_gimbal();
void kill_gimbal();