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
driver::DjiMotorBase* LeftLift_motor = nullptr;
driver::DjiMotorBase* RightLift_motor = nullptr;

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

    fl_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    fl_motor->SetMode(driver::DjiMotorBase::OMEGA);
    fl_motor->SetTransmissionRatio(19);

    fr_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    fr_motor->SetMode(driver::DjiMotorBase::OMEGA);
    fr_motor->SetTransmissionRatio(19);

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

    //保持升降电机位置测试 加入theta
    control::ConstrainedPID::PID_Init_t theta_pid_init = {
        .kp = 500,
        .ki = 0,
        .kd = 0,
        .max_out = 0.5f,
        .max_iout = 0,
        .deadband = 0,                                 // 死区
        .A = 0,                                        // 变速积分所能达到的最大值为A+B
        .B = 0,                                        // 启动变速积分的死区
        .output_filtering_coefficient = 0.1,           // 输出滤波系数
        .derivative_filtering_coefficient = 0,         // 微分滤波系数
        .mode = control::ConstrainedPID::OutputFilter  // 输出滤波
    };

    LeftLift_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    LeftLift_motor->ReInitPID(theta_pid_init, driver::DjiMotorBase::THETA);
    LeftLift_motor->SetMode(driver::DjiMotorBase::THETA |
                            driver::DjiMotorBase::OMEGA |
                            driver::DjiMotorBase::INVERTED);
    LeftLift_motor->SetTransmissionRatio(19);

    RightLift_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    RightLift_motor->ReInitPID(theta_pid_init, driver::DjiMotorBase::THETA);
    RightLift_motor->SetMode(driver::DjiMotorBase::THETA |
                             driver::DjiMotorBase::OMEGA);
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
    const float chassis_ratio = 1.0f / 660.0f * 6 * PI;
    const float lift_ratio = 1.0f / 660.0f;
    bool lift_active = false;
    bool lift_was_moving = false;

    while (true) {
        controller::DbusFrame dbus_state{};

        const bool remote_online = dbus->GetState(dbus_state) && dbus->IsOnline();
        const bool chassis_active = remote_online && dbus_state.left_switch == Mid;
        const bool front_drive_active = remote_online && dbus_state.left_switch == Down &&
                                        fl_motor->IsOnline() && fr_motor->IsOnline();

        if (!remote_online ||
            (dbus_state.left_switch != Mid && dbus_state.left_switch != Down) ||
            !LeftLift_motor->IsOnline() || !RightLift_motor->IsOnline()) {
            lift_active = false;
        } else if (dbus_state.left_switch == Down || lift_active) {
            const float lift_speed =
                dbus_state.left_switch == Down ? -dbus_state.channels[3] * lift_ratio : 0.0f;
            const bool lift_moving = lift_speed != 0.0f;

            if (!lift_active || lift_moving != lift_was_moving) {
                LeftLift_motor->Disable();
                RightLift_motor->Disable();
                const uint8_t lift_mode = lift_moving ? driver::DjiMotorBase::OMEGA
                                                     : (driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA);
                LeftLift_motor->SetMode(lift_mode | driver::DjiMotorBase::INVERTED);
                RightLift_motor->SetMode(lift_mode);

                if (!lift_moving) {
                    // SetTarget reverses the left motor's target in INVERTED mode.
                    LeftLift_motor->SetTarget(-LeftLift_motor->GetOutputShaftTheta());
                    RightLift_motor->SetTarget(RightLift_motor->GetOutputShaftTheta());
                }
            }

            if (lift_moving) {
                LeftLift_motor->SetTarget(lift_speed);
                RightLift_motor->SetTarget(lift_speed);
            }
            lift_active = true;
            lift_was_moving = lift_moving;
        }

        if (!lift_active) {
            LeftLift_motor->Disable();
            RightLift_motor->Disable();
        }

        if (chassis_active) {
            chassis->SetSpeed(
                dbus_state.channels[0] * chassis_ratio,
                dbus_state.channels[1] * chassis_ratio,
                dbus_state.channels[2] * chassis_ratio
            );
            chassis->SetPower(false, 30, 20, 60);
            chassis->Enable();
            chassis->Update();
        } else {
            chassis->Disable();
            if (front_drive_active) {
                bl_motor->Disable();
                br_motor->Disable();

                const float front_speed = dbus_state.channels[1] * chassis_ratio;
                fl_motor->SetTarget(front_speed);
                fr_motor->SetTarget(-front_speed);
                fl_motor->Enable();
                fr_motor->Enable();
            } else {
                chassis->Update();
            }
        }

        if (lift_active) {
            LeftLift_motor->Enable();
            RightLift_motor->Enable();
        }

        LeftLift_motor->PrintData();
        RightLift_motor->PrintData();
        osDelay(10);
    }
}
