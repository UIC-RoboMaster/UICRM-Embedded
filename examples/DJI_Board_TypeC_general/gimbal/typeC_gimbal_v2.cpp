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

#include "bsp_print.h"
#include "cmsis_os.h"
#include "dbus.h"
#include "DjiMotorBase.h"
#include "gimbal_v2.h"
#include "main.h"

static bsp::CAN* can1 = nullptr;
static controller::DBUS* dbus = nullptr;

static driver::DjiMotorBase* pitch_motor = nullptr;
static driver::DjiMotorBase* yaw_motor = nullptr;
static control::GimbalV2* gimbal = nullptr;

const control::gimbal_v2_data_t gimbal_init_data = {
    .pitch_offset_ = 2.8582f,
    .yaw_offset_ = 2.5840f,
    .pitch_max_ = 0.4897f,
    .yaw_max_ = PI,
    .pitch_circle_ = true,
    .yaw_circle_ = true,
};

const osThreadAttr_t gimbalTaskAttribute =
    {.name = "gimbalTask",
     .attr_bits = osThreadDetached,
     .cb_mem = nullptr,
     .cb_size = 0,
     .stack_mem = nullptr,
     .stack_size = 256 * 4,
     .priority = (osPriority_t)osPriorityNormal,
     .tz_module = 0,
     .reserved = 0};
osThreadId_t gimbalTaskHandle;

void gimbalTask(void* arg) {
    UNUSED(arg);

    print("Gimbal Begin!\r\n");

    float pitch_delta, yaw_delta;

    while (true) {
        controller::DbusFrame dbus_state{};
        if (!dbus->IsOnline() || !dbus->GetState(dbus_state)) {
            gimbal->Update();
            osDelay(1);
            continue;
        }

        pitch_delta = dbus_state.channels[3] / 18000.0f / 7.0f;
        yaw_delta = -dbus_state.channels[2] / 18000.0f / 7.0f;
        gimbal->TargetRel(pitch_delta, yaw_delta);
        gimbal->Update();
        osDelay(1);
    }
}

void RM_RTOS_Init(void) {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);
    // print_use_uart(&huart6);
    print_use_rtt();

    can1 = new bsp::CAN(&hcan1, true);
    dbus = new controller::DBUS(&huart3);

    pitch_motor = new driver::Motor6020(can1, 0x206);
    yaw_motor = new driver::Motor6020(can1, 0x208);

    pitch_motor->SetTransmissionRatio(1);
    control::ConstrainedPID::PID_Init_t pitch_theta_pid_init = {
        .kp = 20,
        .ki = 0,
        .kd = 0,
        .max_out = 6 * PI,
        .max_iout = 0,
        .deadband = 0,                                 // 死区
        .A = 0,                                        // 变速积分所能达到的最大值为A+B
        .B = 0,                                        // 启动变速积分的死区
        .output_filtering_coefficient = 0.1,           // 输出滤波系数
        .derivative_filtering_coefficient = 0,         // 微分滤波系数
        .mode = control::ConstrainedPID::OutputFilter  // 输出滤波
    };
    pitch_motor->ReInitPID(pitch_theta_pid_init, driver::DjiMotorBase::THETA);
    control::ConstrainedPID::PID_Init_t pitch_omega_pid_init = {
        .kp = 50,
        .ki = 1,
        .kd = 0,
        .max_out = 16384,
        .max_iout = 2000,
        .deadband = 0,                                          // 死区
        .A = 1.5 * PI,                                          // 变速积分所能达到的最大值为A+B
        .B = 1 * PI,                                            // 启动变速积分的死区
        .output_filtering_coefficient = 0.1,                    // 输出滤波系数
        .derivative_filtering_coefficient = 0,                  // 微分滤波系数
        .mode = control::ConstrainedPID::Integral_Limit |       // 积分限幅
                control::ConstrainedPID::OutputFilter |         // 输出滤波
                control::ConstrainedPID::Trapezoid_Intergral |  // 梯形积分
                control::ConstrainedPID::ChangingIntegralRate,  // 变速积分
    };
    pitch_motor->ReInitPID(pitch_omega_pid_init, driver::DjiMotorBase::OMEGA);
    pitch_motor->SetMode(driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::ABSOLUTE);

    yaw_motor->SetTransmissionRatio(1);
    control::ConstrainedPID::PID_Init_t yaw_theta_pid_init = {
        .kp = 20,
        .ki = 0,
        .kd = 0,
        .max_out = 6 * PI,
        .max_iout = 0,
        .deadband = 0,                                 // 死区
        .A = 0,                                        // 变速积分所能达到的最大值为A+B
        .B = 0,                                        // 启动变速积分的死区
        .output_filtering_coefficient = 0.1,           // 输出滤波系数
        .derivative_filtering_coefficient = 0,         // 微分滤波系数
        .mode = control::ConstrainedPID::OutputFilter  // 输出滤波
    };
    yaw_motor->ReInitPID(yaw_theta_pid_init, driver::DjiMotorBase::THETA);
    control::ConstrainedPID::PID_Init_t yaw_omega_pid_init = {
        .kp = 50,
        .ki = 1,
        .kd = 0,
        .max_out = 16384,
        .max_iout = 2000,
        .deadband = 0,                                          // 死区
        .A = 1.5 * PI,                                          // 变速积分所能达到的最大值为A+B
        .B = 1 * PI,                                            // 启动变速积分的死区
        .output_filtering_coefficient = 0.1,                    // 输出滤波系数
        .derivative_filtering_coefficient = 0,                  // 微分滤波系数
        .mode = control::ConstrainedPID::Integral_Limit |       // 积分限幅
                control::ConstrainedPID::OutputFilter |         // 输出滤波
                control::ConstrainedPID::Trapezoid_Intergral |  // 梯形积分
                control::ConstrainedPID::ChangingIntegralRate,  // 变速积分
    };
    yaw_motor->ReInitPID(yaw_omega_pid_init, driver::DjiMotorBase::OMEGA);
    yaw_motor->SetMode(driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::ABSOLUTE);

    control::gimbal_v2_t gimbal_data;
    gimbal_data.data = gimbal_init_data;
    gimbal_data.pitch_motor = pitch_motor;
    gimbal_data.yaw_motor = yaw_motor;
    //    control::gimbal_pid_t gimbalBasicPID;
    //    {
    //        float pitch_theta_max_iout = 0;
    //        float pitch_theta_max_out = 10;
    //        float pitch_omega_max_iout = 10000;
    //        float pitch_omega_max_out = 30000;
    //        float yaw_theta_max_iout = 0;
    //        float yaw_theta_max_out = 10;
    //        float yaw_omega_max_iout = 5000;  // 10000
    //        float yaw_omega_max_out = 30000;
    //        float* pitch_theta_pid_param = new float[3]{15, 0, 0};
    //        float* pitch_omega_pid_param = new float[3]{1000, 100, 0};
    //        float* yaw_theta_pid_param = new float[3]{15, 0, 0};
    //        float* yaw_omega_pid_param = new float[3]{1000, 100, 0};
    //        gimbalBasicPID.pitch_theta_pid = new control::ConstrainedPID(
    //            pitch_theta_pid_param, pitch_theta_max_iout, pitch_theta_max_out);
    //        gimbalBasicPID.pitch_omega_pid = new control::ConstrainedPID(
    //            pitch_omega_pid_param, pitch_omega_max_iout, pitch_omega_max_out);
    //        gimbalBasicPID.yaw_theta_pid =
    //            new control::ConstrainedPID(yaw_theta_pid_param, yaw_theta_max_iout,
    //            yaw_theta_max_out);
    //        gimbalBasicPID.yaw_omega_pid =
    //            new control::ConstrainedPID(yaw_omega_pid_param, yaw_omega_max_iout,
    //            yaw_omega_max_out);
    //    }
    gimbal = new control::GimbalV2(gimbal_data);
}

void RM_RTOS_Threads_Init(void) {
    gimbalTaskHandle = osThreadNew(gimbalTask, nullptr, &gimbalTaskAttribute);
}

void KillAll() {
    RM_EXPECT_TRUE(false, "Operation killed\r\n");
    while (true) {
        controller::DbusFrame dbus_state{};
        dbus->GetState(dbus_state);

        if (dbus_state.keyboard.bit.V) {
            break;
        }
        pitch_motor->SetOutput(0);
        yaw_motor->SetOutput(0);
        osDelay(10);
    }
}

void RM_RTOS_Default_Task(const void* arg) {
    using enum controller::ThreePositionSwitch;

    UNUSED(arg);

    while (true) {
        controller::DbusFrame dbus_state{};
        dbus->GetState(dbus_state);

        if (dbus_state.keyboard.bit.B || dbus_state.left_switch == Down)
            KillAll();

        set_cursor(0, 0);
        clear_screen();

        print("# %.2f s\r\n", HAL_GetTick() / 1000.0);

        print("\r\n");

        print(
            "CH0: %-4d CH1: %-4d CH2: %-4d CH3: %-4d ",
            dbus_state.channels[0],
            dbus_state.channels[1],
            dbus_state.channels[2],
            dbus_state.channels[3]
        );
        print(
            "SWL: %s SWR: %s @ %d ms\r\n",
            controller::SwitchName(dbus_state.left_switch),
            controller::SwitchName(dbus_state.right_switch),
            dbus->GetLastValidTimeMs()
        );

        pitch_motor->PrintData();
        yaw_motor->PrintData();

        osDelay(100);
    }
}

