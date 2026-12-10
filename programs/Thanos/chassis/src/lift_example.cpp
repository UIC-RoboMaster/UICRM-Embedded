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
#include "chassis.h"
#include "cmsis_os.h"
#include "dbus.h"
#include "bsp_os.h"

bsp::CAN* can = nullptr;
driver::DjiMotorBase* LeftLift_motor = nullptr;
driver::DjiMotorBase* RightLift_motor = nullptr;

control::Chassis* chassis = nullptr;
controller::DBUS* dbus = nullptr;

void RM_RTOS_Init() {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);
    HAL_Delay(200);
    print_use_uart(&huart1);
    can = new bsp::CAN(&hcan1, true);
    LeftLift_motor = new driver::Motor3508(can, 0x206);
    RightLift_motor = new driver::Motor3508(can, 0x205);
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

    LeftLift_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    LeftLift_motor->SetMode(driver::DjiMotorBase::OMEGA);
    LeftLift_motor->SetTransmissionRatio(19);

    RightLift_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    RightLift_motor->SetMode(driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::INVERTED);
    RightLift_motor->SetTransmissionRatio(19);

    LeftLift_motor->Disable();
    RightLift_motor->Disable();

    dbus = new controller::DBUS(&huart3);
    HAL_Delay(300);
}

void RM_RTOS_Default_Task(const void* args) {
    using enum controller::ThreePositionSwitch;
    UNUSED(args);

    osDelay(500);
    const float ratio = 0.5f / 660.0f;

    while (true) {
        controller::DbusFrame dbus_state{};
        if (dbus->GetState(dbus_state) && dbus->IsOnline() &&
            dbus_state.left_switch == Mid &&
            LeftLift_motor->IsOnline() && RightLift_motor->IsOnline()) {
            const float speed = -dbus_state.channels[3] * ratio;

            LeftLift_motor->SetTarget(speed);
            RightLift_motor->SetTarget(speed);
            LeftLift_motor->Enable();
            RightLift_motor->Enable();
            } else {
                LeftLift_motor->Disable();
                RightLift_motor->Disable();
            }

        osDelay(10);
    }
}
