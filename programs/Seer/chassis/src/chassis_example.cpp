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

#include "main.h"

#include "bsp_print.h"
//#include "chassis_data.h"
#include "chassis_v2.h"
#include "cmsis_os.h"
#include "dbus.h"
#include "sbus.h"

bsp::CAN* can = nullptr;
driver::DjiMotorBase* fl_motor = nullptr;
driver::DjiMotorBase* fr_motor = nullptr;
driver::DjiMotorBase* bl_motor = nullptr;
driver::DjiMotorBase* br_motor = nullptr;

control::chassis_v2* chassis = nullptr;
controller::I6x* sbus = nullptr;
controller::DBUS* dbus = nullptr;

void RM_RTOS_Init() {
    HAL_Delay(200);

    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);

    print_use_uart(&huart1, true, 921600);

    can = new bsp::CAN(&hcan2, true);
    fl_motor = new driver::Motor3508(can, 0x204);
    bl_motor = new driver::Motor3508(can, 0x203);
    br_motor = new driver::Motor3508(can, 0x202);
    fr_motor = new driver::Motor3508(can, 0x201);
    control::ConstrainedPID::PID_Init_t omega_pid_init = {
        .kp = 2500,
        .ki = 3,
        .kd = 0,
        .max_out = 30000,
        .max_iout = 10000,
        .deadband = 0,                                          // 死区
        .A = 3 * PI,                                            // 变速积分所能达到的最大值为A+B
        .B = 2 * PI,                                            // 启动变速积分的死区
        .output_filtering_coefficient = 0.1,                    // 输出滤波系数
        .derivative_filtering_coefficient = 0,                  // 微分滤波系数
        .mode = control::ConstrainedPID::Integral_Limit |       // 积分限幅
                control::ConstrainedPID::OutputFilter |         // 输出滤波
                control::ConstrainedPID::Trapezoid_Intergral |  // 梯形积分
                control::ConstrainedPID::ChangingIntegralRate,  // 变速积分
    };

    fl_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    fl_motor->SetMode(driver::DjiMotorBase::OMEGA);
    fl_motor->SetTransmissionRatio(19);

    fr_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    fr_motor->SetMode(driver::DjiMotorBase::OMEGA);
    fr_motor->SetTransmissionRatio(19);

    bl_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    bl_motor->SetMode(driver::DjiMotorBase::OMEGA);
    bl_motor->SetTransmissionRatio(19);

    br_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    br_motor->SetMode(driver::DjiMotorBase::OMEGA);
    br_motor->SetTransmissionRatio(19);

    control::omni::config chassis_data;
    chassis_data.motors[control::chassis_v2_wheel::front_left] = fl_motor;
    chassis_data.motors[control::chassis_v2_wheel::front_right] = fr_motor;
    chassis_data.motors[control::chassis_v2_wheel::back_left] = bl_motor;
    chassis_data.motors[control::chassis_v2_wheel::back_right] = br_motor;
    chassis_data.offset = 0;
    chassis_data.wheel_radius = 0.076f;
    chassis = new control::omni(chassis_data);
    driver::DjiMotorBase::RegisterPreOutputCallback(control::chassis_v2::ApplyPowerLimitWrapper, chassis);
    chassis->Disable();

    sbus = new controller::I6x(&huart3);
    HAL_Delay(300);
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);

    osDelay(500);  // SBUS initialization needs time

    uint32_t last_print_ms = 0;
    while (true) {
        const float ratio = 1.0f / 660.0f * 6 * PI;
        controller::I6xState rc{};
        const bool usable = sbus->GetState(rc) && sbus->IsOnline() && !rc.failsafe && !rc.frame_lost;
        if (usable && rc.sw_d == controller::TwoPositionSwitch::Up) {
            chassis->SetSpeed(rc.channels[0] * ratio, rc.channels[1] * ratio, rc.channels[4] * ratio);
            chassis->Enable();
        } else {
            chassis->SetSpeed(0, 0, 0);
            chassis->Disable();
        }
        // TODO: GetFeedback currently checks IsOnline(), not the old 20 ms wheel sample age.
        const control::chassis_feedback velocity = chassis->GetFeedback();
        chassis->UpdatePower(false, 0, 0, 0);
        chassis->Update();

        const uint32_t now = HAL_GetTick();
        if (now - last_print_ms >= 100) {
            last_print_ms = now;
            print("Chassis vx=%.3f vy=%.3f m/s xy_valid=%d\r\n",
                  velocity.vx, velocity.vy, velocity.valid);
        }
        osDelay(10);
    }
}
