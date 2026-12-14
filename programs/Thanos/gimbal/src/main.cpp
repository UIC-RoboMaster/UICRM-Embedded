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

#include "bsp_os.h"
#include "bsp_print.h"
#include "buzzer_songs.h"
#include "buzzer_task.h"
#include "chassis_task.h"
#include "gimbal_task.h"
#include "imu_task.h"
#include "public_port.h"
#include "referee_task.h"
#include "remote_task.h"
#include "shoot_task.h"
#include "ui_task.h"
#include "user_define.h"
void RM_RTOS_Init(void) {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);

    // print_use_uart(&huart1, true, 921600);
    print_use_rtt();
    init_can();
    // init_batt();
    init_imu();
    init_buzzer();
    init_referee();
    init_remote();
    // init_shoot();
    init_gimbal();
    init_chassis();
    // init_ui();
}

void RM_RTOS_Threads_Init(void) {
    imuTaskHandle = osThreadNew(imuTask, nullptr, &imuTaskAttribute);
    buzzerTaskHandle = osThreadNew(buzzerTask, nullptr, &buzzerTaskAttribute);
    // refereeTaskHandle = osThreadNew(refereeTask, nullptr, &refereeTaskAttribute);        // 裁判系统
    // refereercTaskHandle = osThreadNew(refereercTask, nullptr, &refereercTaskAttribute);  // 裁判系统图传链路
    remoteTaskHandle = osThreadNew(remoteTask, nullptr, &remoteTaskAttribute);
    gimbalTaskHandle = osThreadNew(gimbalTask, nullptr, &gimbalTaskAttribute);
    chassisTaskHandle = osThreadNew(chassisTask, nullptr, &chassisTaskAttribute);
    // hootTaskHandle = osThreadNew(shootTask, nullptr, &shootTaskAttribute);
    // uiTaskHandle = osThreadNew(uiTask, nullptr, &uiTaskAttribute);
    if (ENABLE_UI)
        uiTaskHandle = osThreadNew(uiTask, nullptr, &uiTaskAttribute);
}

void RM_RTOS_Default_Task(const void* arg) {
    UNUSED(arg);
    osDelay(3000);
    Buzzer_Sing(driver::songs::DJI);
    while (true) {
        controller::DbusFrame dbus_state{};
        const bool dbus_has_frame = dbus->GetState(dbus_state);
        set_cursor(0, 0);
        clear_screen();
        const char* mode_name = "UNKNOWN";
        switch (remote_mode) {
            case REMOTE_MODE_PREPARE:
                mode_name = "PREPARE";
                break;
            case REMOTE_MODE_STOP:
                mode_name = "STOP";
                break;
            case REMOTE_MODE_KILL:
                mode_name = "KILL";
                break;
            case REMOTE_MODE_FOLLOW:
                mode_name = "FOLLOW";
                break;
            case REMOTE_MODE_ADVANCED:
                mode_name = "ADVANCED";
                break;
            case REMOTE_MODE_SPIN:
                mode_name = "SPIN";
                break;
            default:
                break;
        }
        print("Mode:%s\r\n", mode_name);
        print(
            "DT7 valid:%d online:%d CH0:%d CH1:%d CH2:%d CH3:%d CH4:%d SWL:%u SWR:%u\r\n",
            dbus_has_frame,
            dbus->IsOnline(),
            dbus_state.channels[0],
            dbus_state.channels[1],
            dbus_state.channels[2],
            dbus_state.channels[3],
            dbus_state.channels[4],
            static_cast<unsigned>(dbus_state.left_switch),
            static_cast<unsigned>(dbus_state.right_switch)
        );

        // Gimbal info
        print(
            "Gimbal target Pitch %.3f Yaw %.3f\r\n",
            wrap<float>(gimbal->getPitchTarget() - gimbal_param->pitch_offset_, -PI, PI),
            wrap<float>(gimbal->getYawTarget() - gimbal_param->yaw_offset_, -PI, PI)
        );
        print("INS Angle: yaw %.3f pitch %.3f roll %.3f\r\n", pitch_curr, yaw_curr, imu->INS_angle[2]);
        osDelay(100);
    }
}
