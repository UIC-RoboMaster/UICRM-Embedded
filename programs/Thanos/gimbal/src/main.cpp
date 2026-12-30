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
#include "lift_task.h"
#include "lock_task.h"
#include "public_port.h"
#include "referee_task.h"
#include "remote_task.h"
#include "user_define.h"

void RM_RTOS_Init(void) {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);
    print_use_rtt();
    init_can();
    init_buzzer();
    init_referee();
    init_remote();
    init_gimbal();
    init_chassis();
}

void RM_RTOS_Threads_Init(void) {
    buzzerTaskHandle = osThreadNew(buzzerTask, nullptr, &buzzerTaskAttribute);
    remoteTaskHandle = osThreadNew(remoteTask, nullptr, &remoteTaskAttribute);
    gimbalTaskHandle = osThreadNew(gimbalTask, nullptr, &gimbalTaskAttribute);
    chassisTaskHandle = osThreadNew(chassisTask, nullptr, &chassisTaskAttribute);
    liftTaskHandle = osThreadNew(liftTask, nullptr, &liftTaskAttribute);
}

void RM_RTOS_Default_Task(const void* arg) {
    UNUSED(arg);
    Buzzer_Sing(driver::songs::DJI);
    while (true) {
        controller::I6xState rc{};
        const bool usable = read_sbus(rc);
        set_cursor(0, 0);
        clear_screen();
        print(
            "Mode:%s Chassis:%s Shoot:%s\r\n",
            robot_mode_str(robot.mode),
            chassis_mode_str(robot.chassis),
            shoot_mode_str(robot.shoot)
        );
        print("Remote usable:%d online:%d CH3:%d CH4:%d\r\n", usable, remote_online(), rc.channels[2], rc.channels[3]);
        print(
            "SwA:%s SwB:%s SwC:%s SwD:%s\r\n",
            controller::SwitchName(rc.sw_a),
            controller::SwitchName(rc.sw_b),
            controller::SwitchName(rc.sw_c),
            controller::SwitchName(rc.sw_d)
        );
        print(
            "Pitch:%.3f Yaw:%.3f Lock:%.3f\r\n",
            pitch_motor->GetTheta(),
            yaw_motor->GetTheta(),
            lock_motor->GetTheta()
        );
        osDelay(100);
    }
}
