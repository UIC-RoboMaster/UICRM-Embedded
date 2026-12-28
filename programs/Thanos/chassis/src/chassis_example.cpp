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
driver::DjiMotorBase* fl_motor = nullptr;
driver::DjiMotorBase* fr_motor = nullptr;
driver::DjiMotorBase* bl_motor = nullptr;
driver::DjiMotorBase* br_motor = nullptr;

control::Chassis* chassis = nullptr;
controller::DBUS* dbus = nullptr;

void RM_RTOS_Init() {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);
    HAL_Delay(200);
    // print_use_uart(&huart1);
    print_use_rtt();
    can = new bsp::CAN(&hcan2, true);
    fl_motor = new driver::Motor3508(can, 0x202);
    fr_motor = new driver::Motor3508(can, 0x201);
    bl_motor = new driver::Motor3508(can, 0x203);
    br_motor = new driver::Motor3508(can, 0x204);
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
    fl_motor->SetTransmissionRatio(3591.0f / 187.0f);

    fr_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    fr_motor->SetMode(driver::DjiMotorBase::OMEGA);
    fr_motor->SetTransmissionRatio(3591.0f / 187.0f);

    bl_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    bl_motor->SetMode(driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::INVERTED);
    bl_motor->SetTransmissionRatio(268.0f / 17.0f);

    br_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    br_motor->SetMode(driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::INVERTED);
    br_motor->SetTransmissionRatio(268.0f / 17.0f);

    driver::DjiMotorBase* motors[control::FourWheel::motor_num];
    motors[control::FourWheel::front_left] = fl_motor;
    motors[control::FourWheel::front_right] = fr_motor;
    motors[control::FourWheel::back_left] = bl_motor;
    motors[control::FourWheel::back_right] = br_motor;

    control::chassis_t chassis_data;
    chassis_data.motors = motors;
    chassis_data.model = control::CHASSIS_MECANUM_WHEEL;
    chassis = new control::Chassis(chassis_data);

    dbus = new controller::DBUS(&huart3);
    HAL_Delay(300);
}

void RM_RTOS_Default_Task(const void* args) {
    using enum controller::ThreePositionSwitch;

    UNUSED(args);

    osDelay(500);  // DBUS initialization needs time
    const float ratio = 1.0f / 660.0f * 6 * PI;

    while (true) {
        controller::DbusFrame dbus_state{};
        if (dbus->GetState(dbus_state) && dbus->IsOnline() && dbus_state.left_switch == Mid) {
            chassis->SetSpeed(
                dbus_state.channels[0] * ratio,
                dbus_state.channels[1] * ratio,
                dbus_state.channels[2] * ratio
            );
            chassis->SetPower(false, 30, 20, 60);
            chassis->Enable();
        } else {
            chassis->Disable();
        }
        chassis->Update();
        osDelay(10);
    }
}
