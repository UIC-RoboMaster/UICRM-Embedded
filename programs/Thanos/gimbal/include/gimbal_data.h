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
#include "gimbal.h"
#include "pid.h"

// basic information of gimbal
const control::gimbal_data_t gimbal_init_data = {
    .pitch_max_ = 20.0f * PI / 180.0f,
};

// 相机云台台架参数，数值以 camera_bench 为准
struct GimbalConfig {
    float deg = 3.14159265f / 180.0f;
    float home_speed = 0.5f;  // 回零速度 [rad/s]

    struct {
        uint16_t id = 0x002;
        uint16_t master_id = 0x000;
        float speed = 3.5f;  // MIT 目标角变化率 [rad/s]
        float kp = 15.0f;
        float kd = 2.0f;
        float pmax = 0.9f;   // rad
        float vmax = 10.0f;  // rad/s
        float tmax = 28.0f;  // N·m
        float sign = -1.0f;
    } pitch;

    struct {
        uint16_t id = 0x001;
        uint16_t master_id = 0x000;
        float speed = 1.0f;  // TODO: 遥控杆改变位置目标的速度 [rad/s]
        float max_speed = 1.0f;  // TODO: POS_VEL 速度限制 [rad/s]
        float sign = 1.0f;  // TODO: 根据电机安装方向设置为 1.0f 或 -1.0f
    } yaw;
};

inline constexpr GimbalConfig gimbal_cfg = {};
