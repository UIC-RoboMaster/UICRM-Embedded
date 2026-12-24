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

#include "DjiMotorBase.h"
#include "bsp_gpio.h"
#include "bsp_os.h"
#include "bsp_print.h"
#include "cmsis_os.h"
#include "main.h"
#include "pid.h"
#include "tim.h"
#include "vofa.h"

#define KEY_GPIO_GROUP KEY_GPIO_Port
#define KEY_GPIO_PIN KEY_Pin

static bsp::CAN* can1 = nullptr;
static driver::Motor6020* motor1 = nullptr;

// ---------------------------------------------------------------------------
// VOFA+ JustFloat 波形输出
// 在 VOFA+ 中按以下顺序配置 3 个通道（JustFloat 协议）：
//   CH0: omega_target  速度环目标 [rad/s]
//   CH1: omega_actual  速度环实际（输出轴角速度）[rad/s]
//   CH2: output        最终下发电流指令
// ---------------------------------------------------------------------------
static driver::Vofa vofa;

static float ch_omega_target = 0.f;
static float ch_omega_actual = 0.f;
static float ch_output = 0.f;

static const float* VofaChannels[] = {
    &ch_omega_target,
    &ch_omega_actual,
    &ch_output,
};

static const osThreadAttr_t vofaTaskAttribute = {
    .name = "vofaTask",
    .attr_bits = osThreadDetached,
    .cb_mem = nullptr,
    .cb_size = 0,
    .stack_mem = nullptr,
    .stack_size = 256 * 4,
    .priority = (osPriority_t)osPriorityNormal,
    .tz_module = 0,
    .reserved = 0,
};
static osThreadId_t vofaTaskHandle;

static void vofaTask(void* arg) {
    UNUSED(arg);
    while (true) {
        ch_omega_target = motor1->GetTarget();
        ch_omega_actual = motor1->GetOutputShaftOmega();
        ch_output = static_cast<float>(motor1->GetOutput());

        vofa.Send();
        osDelay(2);  // 500 Hz 发送波形
    }
}

void RM_RTOS_Init() {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);

    // VOFA+ 走二进制 JustFloat，提高波特率以支持高频波形，且不要再用 print()/clear_screen()
    print_use_uart(&huart1, true, 921600);
    can1 = new bsp::CAN(&hcan1, true);
    motor1 = new driver::Motor6020(can1, 0x209, 0x2fe);
    motor1->SetTransmissionRatio(1);
    control::ConstrainedPID::PID_Init_t omega_pid_init = {
        .kp = 80,
        .ki = 1,
        .kd = 0,
        .max_out = 16384,
        .max_iout = 2000,
        .deadband = 0,                                          // 死区
        .A = 2 * PI,                                            // 变速积分所能达到的最大值为A+B
        .B = 1.5 * PI,                                          // 启动变速积分的死区
        .output_filtering_coefficient = 0.1,                    // 输出滤波系数
        .derivative_filtering_coefficient = 0,                  // 微分滤波系数
        .mode = control::ConstrainedPID::Integral_Limit |       // 积分限幅
                control::ConstrainedPID::OutputFilter |         // 输出滤波
                control::ConstrainedPID::Trapezoid_Intergral |  // 梯形积分
                control::ConstrainedPID::ChangingIntegralRate,  // 变速积分
    };
    motor1->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    motor1->SetMode(driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::ABSOLUTE);

    // Snail need to be run at idle throttle for some
    HAL_Delay(1000);

    // 绑定 VOFA+ 波形通道（使用 print_uart，与打印互斥）
    vofa.Attach(print_uart);
    vofa.BindChannels(VofaChannels, sizeof(VofaChannels) / sizeof(VofaChannels[0]));
}

void RM_RTOS_Threads_Init(void) {
    vofaTaskHandle = osThreadNew(vofaTask, nullptr, &vofaTaskAttribute);
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);
    bsp::GPIO key(KEY_GPIO_GROUP, KEY_GPIO_PIN);
    int current = 0;
    while (true) {
        // 注意：此处不要调用 set_cursor/clear_screen/PrintData，
        // 否则文本会混入 VOFA+ 的 JustFloat 二进制流，破坏波形。
        if (key.Read() == 0) {
            osDelay(30);
            if (key.Read() == 1)
                continue;
            while (key.Read() == 0) {
                osDelay(30);
            }
            if (current == 0) {
                current = 10000;
                motor1->SetTarget(6 * PI);
            } else {
                current = 0;
                motor1->SetTarget(0);
            }

            osDelay(20);
        }
        osDelay(20);
    }
}
