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

#include <cmath>

#include "DjiMotorBase.h"
#include "bsp_batteryvol.h"
#include "bsp_can.h"
#include "bsp_print.h"
#include "buzzer_notes.h"
#include "buzzer_task.h"
#include "chassis_can_bridge.h"
#include "canBridge_link.h"
#include "chassis_v2.h"
#include "cmsis_os.h"
#include "imu_task.h"
#include "supercap.h"

bsp::CAN* can1 = nullptr;
bsp::CAN* can2 = nullptr;

driver::DjiMotorBase* fl_motor = nullptr;
driver::DjiMotorBase* fr_motor = nullptr;
driver::DjiMotorBase* bl_motor = nullptr;
driver::DjiMotorBase* br_motor = nullptr;

driver::SuperCap* super_cap = nullptr;

control::chassis_v2* chassis = nullptr;

communication::chassis_can_bridge* chassis_bridge = nullptr;

bsp::BatteryVol* battery_vol = nullptr;

namespace {
    // 本轮读取的云台数据；Read 接口负责缓存复制、超时判断和失效清零。
    struct ChassisBridgeInput {
        bool gimbal_online = false;
        uint32_t gimbal_sequence = 0;
        uint32_t gimbal_uptime_ms = 0;

        control::chassis_speed target{};
        bool chassis_enable = false;
        bool system_enable = false;
        bool command_valid = false;

        control::chassis_power power{};
        bool power_valid = false;
    };

    // 0x80 RX：云台心跳。0~3：uint32 序号；4~7：uint32 开机时间 [ms]。
    // 只用于链路诊断，底盘启停仍以运动指令和功率参数的有效期为准。
    void receive_gimbal_heartbeat(ChassisBridgeInput& input) {
        input.gimbal_online = chassis_bridge->ReadHeartbeat(true, input.gimbal_sequence, input.gimbal_uptime_ms);
    }

    // 0x81 TX：底盘心跳。序号由组件自动递增，开机时间由本任务提供。
    void send_chassis_heartbeat(uint32_t now) {
        static bool heartbeat_sent = false;
        static uint32_t last_heartbeat_ms = 0;
        if (!heartbeat_sent || now - last_heartbeat_ms >= chassis_link::heartbeat::send_period_ms) {
            chassis_bridge->SendHeartbeat(false, now);
            last_heartbeat_ms = now;
            heartbeat_sent = true;
        }
    }

    // 0x82 RX：0~5 为 float16 x/y/turn；6 的 bit0/1 为底盘/系统使能；7 保留。
    // target 是等效轮速控制量，不是反馈的 m/s、rad/s。
    void receive_chassis_command(ChassisBridgeInput& input) {
        input.command_valid = chassis_bridge->ReadCommand(input.target, input.chassis_enable, input.system_enable);
    }

    // 0x83 TX：0~5 为 float16 vx/vy/vt；6 为电机在线掩码；7 为状态标志。
    // 电机 bit0~3：FL/FR/BL/BR；
    // 状态 bit0~3：使能/IMU 已校准/错误/功率限制开启。
    void send_chassis_feedback(
        driver::DjiMotorBase* const motors[control::chassis_v2_wheel::count],
        const ChassisBridgeInput& input,
        bool imu_calibrated
    ) {
        // XY 来自轮速，转速直接使用平装 IMU 的 Z 轴角速度。
        // TODO: GetFeedback() 目前只检查电机在线状态，尚未检查 20 ms 轮速帧龄。
        const control::chassis_feedback current_chassis = chassis->GetFeedback();
        control::chassis_state state{};
        state.enabled = chassis->IsEnabled();
        state.feedback_vx = current_chassis.vx;
        state.feedback_vy = current_chassis.vy;
        state.feedback_vt = imu->DataReady() ? imu->INS_gyro[2] : 0.0f;

        uint8_t motors_online = 0;
        for (int i = 0; i < control::chassis_v2_wheel::count; ++i) {
            if (motors[i]->IsOnline()) {
                motors_online |= 1u << i;  // 位序与 chassis_motor 一致：FL/FR/BL/BR
            }
        }

        uint8_t status = 0;
        if (imu_calibrated) {
            status |= communication::chassis_status::imu_calibrated;
        }
        // TODO: 协议支持独立 XY/yaw 有效性前，任一路无效均标记整帧错误。
        if (!current_chassis.valid || !input.power_valid) {
            status |= communication::chassis_status::error;
        }
        if (input.power_valid && input.power.enabled) {
            status |= communication::chassis_status::power_limit_on;
        }
        chassis_bridge->SendFeedback(state, motors_online, status);
    }

    // 0x84 RX：0 功率限制开关；1 功率上限 [W]；2 缓冲百分比；3 保留；4~7 float32 电压 [V]。
    // enabled 控制功率限制；voltage 为 0 时使用底盘本地电压。
    void receive_chassis_power(ChassisBridgeInput& input) {
        input.power_valid = chassis_bridge->ReadPower(input.power);
    }
}  // namespace

void RM_RTOS_Init() {
    HAL_Delay(100);

    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);

    // print_use_uart(&huart1, true, 912600);
    print_use_rtt();

    can1 = new bsp::CAN(&hcan1, true);
    can2 = new bsp::CAN(&hcan2, false);

    fl_motor = new driver::Motor3508(can2, 0x204);
    fr_motor = new driver::Motor3508(can2, 0x201);
    bl_motor = new driver::Motor3508(can2, 0x203);
    br_motor = new driver::Motor3508(can2, 0x205);


    control::ConstrainedPID::PID_Init_t omega_pid_init = {
        .kp = 2500,
        .ki = 3,
        .kd = 0,
        .max_out = 16384,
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

    /* 超级电容逻辑
    driver::supercap_init_t supercap_init = {
        .can = can1,
        .tx_id = 0x02e,
        .tx_settings_id = 0x02f,
        .rx_id = 0x030,
    };

    super_cap = new driver::SuperCap(supercap_init);
    super_cap->Disable();
    super_cap->TransmitSettings();
    super_cap->Enable();
    super_cap->TransmitSettings();
    super_cap->SetMaxVoltage(24.0f);
    super_cap->SetPowerTotal(100.0f);
    super_cap->SetMaxChargePower(150.0f);
    super_cap->SetMaxDischargePower(250.0f);
    super_cap->SetPerferBuffer(50.0f);
    */

    control::omni::config chassis_data;
    chassis_data.motors[control::chassis_v2_wheel::front_left] = fl_motor;
    chassis_data.motors[control::chassis_v2_wheel::front_right] = fr_motor;
    chassis_data.motors[control::chassis_v2_wheel::back_left] = bl_motor;
    chassis_data.motors[control::chassis_v2_wheel::back_right] = br_motor;
    chassis_data.offset = 0;
    chassis_data.wheel_radius = 0.076f;
    chassis_data.max_motor_speed = 2 * PI * 7;

    chassis = new control::omni(chassis_data, super_cap);
    driver::DjiMotorBase::RegisterPreOutputCallback(control::chassis_v2::ApplyPowerLimitWrapper, chassis);

    communication::chassis_can_bridge_config bridge_config;
    bridge_config.local_address = chassis_link::address::chassis;
    bridge_config.peer_address = chassis_link::address::gimbal;
    bridge_config.command_timeout_ms = chassis_link::command::timeout_ms;
    bridge_config.power_timeout_ms = chassis_link::power::timeout_ms;
    bridge_config.heartbeat_timeout_ms = chassis_link::heartbeat::timeout_ms;
    chassis_bridge = new communication::chassis_can_bridge(can1, bridge_config);

    battery_vol = new bsp::BatteryVol(&hadc3, ADC_CHANNEL_8, 1, ADC_SAMPLETIME_3CYCLES);

    init_imu();

    HAL_Delay(300);
    init_buzzer();
}

void RM_RTOS_Threads_Init() {
    imuTaskHandle = osThreadNew(imuTask, nullptr, &imuTaskAttribute);
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);

    chassis->Disable();
    osDelay(50);

    imu->Calibrate();

    while (!imu->CaliDone()) {
        osDelay(1);
    }
    Buzzer_Sing(Mario);
    chassis->Enable();

    driver::DjiMotorBase* const motors[control::chassis_v2_wheel::count] = {fl_motor, fr_motor, bl_motor, br_motor};
    uint32_t last_print_ms = 0;

    while (true) {
        const uint32_t now = HAL_GetTick();

        // 字节解包在 CAN 回调内完成；这里读取本轮输入并独立发送心跳。
        ChassisBridgeInput input{};
        receive_gimbal_heartbeat(input);  // 0x80 RX
        send_chassis_heartbeat(now);      // 0x81 TX
        receive_chassis_command(input);   // 0x82 RX
        receive_chassis_power(input);     // 0x84 RX，须先于控制及 0x83 反馈处理

        // 更新功率限制；功率参数失效时采用零功率预算并停车。
        const control::chassis_power& power = input.power;
        if (input.power_valid) {
            chassis->UpdatePower(power.enabled, power.max_watt, power.voltage, power.buffer_percent);
        } else {
            // TODO:功率限制
            chassis->UpdatePower(true, 0, 0, 0);
        }
        const float local_voltage = battery_vol->GetBatteryVol();
        chassis->UpdatePowerVoltage(local_voltage);

        // 底盘启停只由本任务执行；校准完成不代表收到使能指令。
        const control::chassis_speed& target = input.target;
        const bool imu_calibrated = imu->CaliDone();
        if (input.command_valid && input.power_valid && input.chassis_enable && input.system_enable && imu_calibrated &&
            chassis->SetSpeed(target.x, target.y, target.turn)) {
            chassis->Enable();
        } else {
            chassis->Disable();
        }
        chassis->Update();

        // 0x83 TX：控制更新后再反馈，使能状态和功率标志对应本轮处理结果。
        send_chassis_feedback(motors, input, imu_calibrated);

        // 诊断每 100 ms 输出一次；云台心跳超时不替代指令/功率超时停车。
        if (now - last_print_ms >= 100) {
            last_print_ms = now;
            print(
                "Gimbal heartbeat=%d seq=%lu uptime=%lu ms command=%d power=%d\r\n",
                input.gimbal_online,
                static_cast<unsigned long>(input.gimbal_sequence),
                static_cast<unsigned long>(input.gimbal_uptime_ms),
                input.command_valid,
                input.power_valid
            );
            // command/power 只表示帧有效；使能、目标和预算用于区分失联与主动停车。
            print(
                "Chassis t=%lu enable=%d cmd_enable=%d sys_enable=%d imu=%d target=%.2f,%.2f,%.2f\r\n",
                static_cast<unsigned long>(now),
                chassis->IsEnabled(),
                input.chassis_enable,
                input.system_enable,
                imu_calibrated,
                target.x, target.y, target.turn
            );
            print(
                "Power limit=%d watts=%.1f buffer=%u local_voltage=%.2f output=%d,%d,%d,%d\r\n",
                power.enabled, power.max_watt, static_cast<unsigned int>(power.buffer_percent), local_voltage,
                fl_motor->GetOutput(), fr_motor->GetOutput(), bl_motor->GetOutput(), br_motor->GetOutput()
            );
            // ESR/TSR 是当前硬件快照；HAL error 可能保留历史错误，不能单独据此判断仍在故障。
            print(
                "CAN1 ESR=%08lx TSR=%08lx error=%08lx CAN2 ESR=%08lx TSR=%08lx error=%08lx\r\n",
                static_cast<unsigned long>(hcan1.Instance->ESR),
                static_cast<unsigned long>(hcan1.Instance->TSR),
                static_cast<unsigned long>(hcan1.ErrorCode),
                static_cast<unsigned long>(hcan2.Instance->ESR),
                static_cast<unsigned long>(hcan2.Instance->TSR),
                static_cast<unsigned long>(hcan2.ErrorCode)
            );
            print_enabled("fl_motor", fl_motor->IsOnline());
            print_enabled("fr_motor", fr_motor->IsOnline());
            print_enabled("bl_motor", bl_motor->IsOnline());
            print_enabled("br_motor", br_motor->IsOnline());
            print("\r\n");
        }

        osDelay(chassis_link::feedback::send_period_ms);
    }
}
