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
# useful, but WITHOUT ANY WARRANTY; without even the        #
# implied warranty of MERCHANTABILITY or FITNESS FOR A     #
# PARTICULAR PURPOSE.  See the GNU General Public           #
# License for more details.                                #
#                                                          #
# You should have received a copy of the GNU General Public #
# License along with this program.  If not, see             #
# <https://www.gnu.org/licenses/>.                          #
###########################################################*/

#include "DjiMotorBase.h"
#include "bsp_print.h"
#include "cmsis_os.h"
#include "main.h"
#include "pid.h"

static bsp::CAN* can1 = nullptr;
static driver::Motor3508* motor1 = nullptr;

void RM_RTOS_Init() {
    print_use_uart(&huart1);
    can1 = new bsp::CAN(&hcan1, false);
    motor1 = new driver::Motor3508(can1, 0x201);
    motor1->SetTransmissionRatio(19);

    control::ConstrainedPID::PID_Init_t theta_pid_init = {
        .kp = 20,
        .ki = 0,
        .kd = 0,
        .max_out = 15 * PI,
        .max_iout = 0,
        .deadband = 0,
        .A = 0,
        .B = 0,
        .output_filtering_coefficient = 0.1,
        .derivative_filtering_coefficient = 0,
        .mode = control::ConstrainedPID::OutputFilter,
    };
    motor1->ReInitPID(theta_pid_init, driver::DjiMotorBase::THETA);

    control::ConstrainedPID::PID_Init_t omega_pid_init = {
        .kp = 2500,
        .ki = 3,
        .kd = 0,
        .max_out = 30000,
        .max_iout = 10000,
        .deadband = 0,
        .A = 3 * PI,
        .B = 2 * PI,
        .output_filtering_coefficient = 0.1,
        .derivative_filtering_coefficient = 0,
        .mode = control::ConstrainedPID::Integral_Limit | control::ConstrainedPID::OutputFilter |
                control::ConstrainedPID::Trapezoid_Intergral | control::ConstrainedPID::ChangingIntegralRate,
    };
    motor1->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);

    // Keep the motor in NONE mode until valid feedback arrives.
    HAL_Delay(1000);
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);

    while (!motor1->IsOnline()) {
        print("Waiting for M3508 feedback...\r\n");
        osDelay(100);
    }

    motor1->SetMode(driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA);
    motor1->SetTarget(motor1->GetOutputShaftTheta());

    while (true) {
        motor1->PrintData();
        osDelay(20);
    }
}
