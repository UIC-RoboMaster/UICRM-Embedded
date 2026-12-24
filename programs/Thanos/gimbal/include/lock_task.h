#pragma once
#include "DjiMotorBase.h"

constexpr uint16_t RX_ID = 0x202;
constexpr float RATIO = 19.0f;
constexpr int OPEN_RAW = 3978;
constexpr int CLOSED_RAW = 5192;
constexpr int16_t HOLD_RAW = 1200;
constexpr uint32_t START_MS = 400;

constexpr control::ConstrainedPID::PID_Init_t zero_pid_init = {
    .kp = 0.0f,
    .ki = 0.0f,
    .kd = 0.0f,
    .max_out = 0.0f,
    .max_iout = 0.0f,
    .deadband = 0.0f,
    .A = 0.0f,
    .B = 0.0f,
    .output_filtering_coefficient = 0.0f,
    .derivative_filtering_coefficient = 0.0f,
    .mode = control::ConstrainedPID::Integral_Limit,
};

constexpr control::ConstrainedPID::PID_Init_t move_theta_pid_init = {
    .kp = 125.0f,
    .ki = 0.0f,
    .kd = 0.0f,
    .max_out = 2.3f,
    .max_iout = 0.0f,
    .deadband = 0.0f,
    .A = 0.0f,
    .B = 0.0f,
    .output_filtering_coefficient = 0.1f,
    .derivative_filtering_coefficient = 0.0f,
    .mode = control::ConstrainedPID::OutputFilter,
};

constexpr control::ConstrainedPID::PID_Init_t move_omega_pid_init = {
    .kp = 3000.0f,
    .ki = 2.16f,
    .kd = 0.0f,
    .max_out = 7000.0f,
    .max_iout = 3500.0f,
    .deadband = 0.0f,
    .A = 3.0f * PI,
    .B = 2.0f * PI,
    .output_filtering_coefficient = 0.1f,
    .derivative_filtering_coefficient = 0.0f,
    .mode = control::ConstrainedPID::Integral_Limit | control::ConstrainedPID::OutputFilter |
            control::ConstrainedPID::Trapezoid_Intergral | control::ConstrainedPID::ChangingIntegralRate,
};

constexpr control::ConstrainedPID::PID_Init_t hold_theta_pid_init = {
    .kp = 65.0f,
    .ki = 0.0f,
    .kd = 0.0f,
    .max_out = 0.6f,
    .max_iout = 0.0f,
    .deadband = 0.02f * PI / 180.0f,
    .A = 0.0f,
    .B = 0.0f,
    .output_filtering_coefficient = 0.1f,
    .derivative_filtering_coefficient = 0.0f,
    .mode = control::ConstrainedPID::OutputFilter,
};

constexpr control::ConstrainedPID::PID_Init_t hold_omega_pid_init = {
    .kp = 2000.0f,
    .ki = 0.0f,
    .kd = 0.0f,
    .max_out = static_cast<float>(HOLD_RAW),
    .max_iout = 0.0f,
    .deadband = 0.0f,
    .A = 0.0f,
    .B = 0.0f,
    .output_filtering_coefficient = 0.1f,
    .derivative_filtering_coefficient = 0.0f,
    .mode = control::ConstrainedPID::Integral_Limit | control::ConstrainedPID::OutputFilter,
};

extern driver::Motor3508* lock_motor;

void init_lock();
void lock_register_callback();
void lock_update();
