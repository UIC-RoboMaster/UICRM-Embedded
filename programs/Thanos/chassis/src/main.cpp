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

#include "DjiMotorBase.h"
#include "bsp_batteryvol.h"
#include "bsp_can.h"
#include "bsp_print.h"
#include "buzzer_task.h"
#include "chassis.h"
#include "cmsis_os.h"
#include "lift_task.h"
#include "supercap.h"

bsp::CAN* can1 = nullptr;
bsp::CAN* can2 = nullptr;

driver::DjiMotorBase* fl_motor = nullptr;
driver::DjiMotorBase* fr_motor = nullptr;
driver::DjiMotorBase* bl_motor = nullptr;
driver::DjiMotorBase* br_motor = nullptr;
driver::DjiMotorBase* LeftLift_motor = nullptr;
driver::DjiMotorBase* RightLift_motor = nullptr;

driver::SuperCap* super_cap = nullptr;

control::Chassis* chassis = nullptr;

communication::CanBridge* can_bridge = nullptr;

bsp::BatteryVol* battery_vol = nullptr;

void RM_RTOS_Init() {
    HAL_Delay(100);
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);
    print_use_rtt();

    can1 = new bsp::CAN(&hcan1, true);
    can2 = new bsp::CAN(&hcan2, true);

    fl_motor = new driver::Motor3508(can2, 0x202);
    fr_motor = new driver::Motor3508(can2, 0x201);
    bl_motor = new driver::Motor3508(can2, 0x203);
    br_motor = new driver::Motor3508(can2, 0x204);

    LeftLift_motor = new driver::Motor3508(can2, 0x206);
    RightLift_motor = new driver::Motor3508(can2, 0x205);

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

    // TODO: Disable?
    LeftLift_motor->Disable();
    RightLift_motor->Disable();

    // driver::supercap_init_t supercap_init = {
    //     .can = can1,
    //     .tx_id = 0x02e,
    //     .tx_settings_id = 0x02f,
    //     .rx_id = 0x030,
    // };
    //
    // super_cap = new driver::SuperCap(supercap_init);
    // super_cap->Disable();
    // super_cap->TransmitSettings();
    // super_cap->Enable();
    // super_cap->TransmitSettings();
    // super_cap->SetMaxVoltage(24.0f);
    // super_cap->SetPowerTotal(100.0f);
    // super_cap->SetMaxChargePower(150.0f);
    // super_cap->SetMaxDischargePower(250.0f);
    // super_cap->SetPerferBuffer(50.0f);

    can_bridge = new communication::CanBridge(can1, 0x52);

    driver::DjiMotorBase* motors[control::FourWheel::motor_num];
    motors[control::FourWheel::front_left] = fl_motor;
    motors[control::FourWheel::front_right] = fr_motor;
    motors[control::FourWheel::back_left] = bl_motor;
    motors[control::FourWheel::back_right] = br_motor;

    control::chassis_t chassis_data;
    chassis_data.motors = motors;
    chassis_data.model = control::CHASSIS_MECANUM_WHEEL;

    // chassis_data.has_super_capacitor = false;
    // chassis_data.super_capacitor = super_cap;

    chassis = new control::Chassis(chassis_data);

    chassis->SetMaxMotorSpeed(2 * PI * 7);

    chassis->CanBridgeSetTxId(0x51);
    can_bridge->RegisterRxCallback(0x70, chassis->CanBridgeUpdateEventXYWrapper, chassis);
    can_bridge->RegisterRxCallback(0x71, chassis->CanBridgeUpdateEventTurnWrapper, chassis);
    can_bridge->RegisterRxCallback(0x72, chassis->CanBridgeUpdateEventPowerLimitWrapper, chassis);
    can_bridge->RegisterRxCallback(0x73, chassis->CanBridgeUpdateEventCurrentPowerWrapper, chassis);
    can_bridge->RegisterRxCallback(0x74, update_lift_command, nullptr);

    battery_vol = new bsp::BatteryVol(&hadc3, ADC_CHANNEL_8, 1, ADC_SAMPLETIME_3CYCLES);

    HAL_Delay(300);
    init_buzzer();
}

void RM_RTOS_Threads_Init() {
    liftTaskHandle = osThreadNew(liftTask, nullptr, &liftTaskAttribute);
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);

    // 升降调试版启动标记：两短一长，音调逐级升高。
    using driver::BuzzerNote;
    static constexpr driver::BuzzerNoteDelayed lift_boot[] = {
        {BuzzerNote::Do1M, 120}, {BuzzerNote::Silent, 90},
        {BuzzerNote::So5M, 120}, {BuzzerNote::Silent, 90},
        {BuzzerNote::Do1H, 420}, {BuzzerNote::Finish, 0}
    };
    osDelay(500);
    Buzzer_Sing(lift_boot);

    while (true) {
        chassis->UpdatePowerVoltage(battery_vol->GetBatteryVol());
        chassis->Update();
        osDelay(10);
    }
}
