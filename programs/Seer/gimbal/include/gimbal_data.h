/*###########################################################
 # Copyright (c) 2026-2027. BNU-HKBU UIC RoboMaster         #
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
#include "gimbal_DoubleYaw.h"
#include "pid.h"

constexpr uint16_t lower_yaw_id = 0x208;
constexpr uint16_t upper_yaw_id = 0x206;
constexpr uint16_t pitch_id = 0x205;

// Gimbal data
const control::gimbal_DoubleYaw_data_t gimbal_init_data = {
    .pitch_offset_ = 4.35,
    .pitch_max_ = 1,
    .pitch_inverted = false,  // task 直接传入 pitch 目标/增量，不再两次反号。
    .pitch_deadband = 0,

    .upper_yaw_offset_ = 3.1,
    .upper_yaw_max_ = PI / 2,
    .upper_yaw_circle_ = false,
    .upper_yaw_inverted = false,  // 小 yaw 编码器增大时，IMU yaw 同向增大。
    .upper_yaw_deadband = PI / 180.0f,

    .lower_yaw_offset_ = 3.9f,
    .lower_yaw_max_ = PI,
    .lower_yaw_circle_ = true,
    .lower_yaw_inverted = false,  // 大 yaw 编码器增大时，IMU yaw 同向增大。
    .lower_yaw_deadband = PI / 180.0f,

};

// Pitch
const control::ConstrainedPID::PID_Init_t pitch_omega_pid_init = {
    .kp = 1500,
    .ki = 5,
    .kd = 0,
    .max_out = 16384,  // 最大电流输出，参考说明书
    .max_iout = 5000,
    .deadband = 0,                                                // 死区
    .A = 1.5f,  // Taper same-sign accumulation from 0.5 to 2 rad/s speed error.
    .B = 0.5f,
    .output_filtering_coefficient = 0.1,                          // 输出滤波系数
    .derivative_filtering_coefficient = 0,                        // 微分滤波系数
    .mode = control::ConstrainedPID::Integral_Limit |
            control::ConstrainedPID::OutputFilter |               // 输出滤波
            control::ConstrainedPID::ChangingIntegralRate
};

const control::ConstrainedPID::PID_Init_t pitch_theta_pid_init = {
    .kp = 20,
    .ki = 0,
    .kd = 0,
    .max_out = 6 * PI,  // Position-loop output is a speed command in rad/s.
    .max_iout = 0,
    .deadband = 0,                                 // 死区
    .A = 0,                                        // 变速积分所能达到的最大值为A+B
    .B = 0,                                        // 启动变速积分的死区
    .output_filtering_coefficient = 0.1,           // 输出滤波系数
    .derivative_filtering_coefficient = 0,         // 微分滤波系数
    .mode = control::ConstrainedPID::Integral_Limit |
            control::ConstrainedPID::OutputFilter                // 输出滤波
};


// 小 yaw
const control::ConstrainedPID::PID_Init_t upper_yaw_omega_pid_init = {
    .kp = 750,
    .ki = 2,
    .kd = 0,
    .max_out = 5000,
    .max_iout = 500,
    .deadband = 0,                                          // 死区
    .A = 1.5 * PI,                                          // 变速积分所能达到的最大值为A+B
    .B = 1 * PI,                                            // 启动变速积分的死区
    .output_filtering_coefficient = 0.1,                    // 不平滑输出
    .derivative_filtering_coefficient = 0,             // 微分滤波系数
    .mode = control::ConstrainedPID::Integral_Limit |       // 积分限幅
            control::ConstrainedPID::OutputFilter |               // 输出滤波
            control::ConstrainedPID::Trapezoid_Intergral |  // 梯形积分
            control::ConstrainedPID::ChangingIntegralRate,  // 变速积分
};

const control::ConstrainedPID::PID_Init_t upper_yaw_theta_pid_init = {
    .kp = 8,
    .ki = 0,
    .kd = 0,
    .max_out = 8 * PI,  // 角度环输出是 rad/s，速度补偿在此输出之后叠加。
    .max_iout = 0,
    .deadband = 0,                               // 死区
    .A = 0,                                        // 变速积分所能达到的最大值为A+B
    .B = 0,                                        // 启动变速积分的死区
    .output_filtering_coefficient = 0.1,           // 不平滑输出
    .derivative_filtering_coefficient = 0,         // 微分滤波系数
    .mode = control::ConstrainedPID::Integral_Limit |
        control::ConstrainedPID::OutputFilter               // 输出滤波
};

// 大 yaw
const control::ConstrainedPID::PID_Init_t lower_yaw_omega_pid_init = {
    .kp = 560,
    .ki = 3,
    .kd = 300,
    .max_out = 10000,
    .max_iout = 7000,
    .deadband = 0,
    .A = 1.5 * PI,
    .B = PI,
    .output_filtering_coefficient = 0.1,
    .derivative_filtering_coefficient = 0.0005,
    .mode = control::ConstrainedPID::Integral_Limit |
            control::ConstrainedPID::OutputFilter |               // 输出滤波
            control::ConstrainedPID::Trapezoid_Intergral |
            control::ConstrainedPID::ChangingIntegralRate,
};

const control::ConstrainedPID::PID_Init_t lower_yaw_theta_pid_init = {
    .kp = 2,
    .ki = 0,
    .kd = 800,
    .max_out = 2 * PI,
    .max_iout = 0,
    .deadband = 0,
    .A = 0,
    .B = 0,
    .output_filtering_coefficient = 0.1,
    .derivative_filtering_coefficient = 0.0001,
    .mode = control::ConstrainedPID::Integral_Limit |
            control::ConstrainedPID::OutputFilter                // 输出滤波
};
