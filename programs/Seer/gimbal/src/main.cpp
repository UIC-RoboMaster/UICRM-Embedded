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
#include <cstring>

#include "bsp_os.h"
#include "bsp_print.h"
#include "buzzer_notes.h"
#include "buzzer_task.h"
#include "chassis_task.h"
#include "cmsis_os.h"
#include "gimbal_task.h"
#include "imu_task.h"
#ifdef HAS_MINIPC
#include "minipc_task.h"
#endif
#include "public_port.h"
#include "referee_task.h"
#include "remote_task.h"
#include "shoot_task.h"
#include "usart.h"

void RM_RTOS_Init(void) {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);
    // print_use_uart(&huart6, true, 921600);
    print_use_rtt();

    init_can();
    init_batt();
    init_imu();
    init_buzzer();
#if defined(HAS_REFEREE) || defined(HAS_MINIPC)
    init_referee();
#endif
#ifdef HAS_MINIPC
    init_minipc();
#endif
    init_remote();
    init_shoot();
    init_gimbal();
    init_chassis();
    // init_ui();
}

void RM_RTOS_Threads_Init(void) {
    imuTaskHandle = osThreadNew(imuTask, nullptr, &imuTaskAttribute);
    buzzerTaskHandle = osThreadNew(buzzerTask, nullptr, &buzzerTaskAttribute);
    remoteTaskHandle = osThreadNew(remoteTask, nullptr, &remoteTaskAttribute);
    gimbalTaskHandle = osThreadNew(gimbalTask, nullptr, &gimbalTaskAttribute);
    chassisTaskHandle = osThreadNew(chassisTask, nullptr, &chassisTaskAttribute);
    shootTaskHandle = osThreadNew(shootTask, nullptr, &shootTaskAttribute);
#ifdef HAS_MINIPC
    minipcTaskHandle = osThreadNew(minipcTask, nullptr, &minipcTaskAttribute);
#endif
    // if (ENABLE_UI)
    //     uiTaskHandle = osThreadNew(uiTask, nullptr, &uiTaskAttribute);
}

void RM_RTOS_Default_Task(const void* arg) {
    UNUSED(arg);
    osDelay(100);
    if (buzzer && buzzerTaskHandle)
        Buzzer_Sing(DJI);

    while (true) {
        set_cursor(0, 0);
        clear_screen();

        // Mode info
        const RobotState state = robot;
        print("Active:%d Jam:%d\r\n", robot_running(state), jam_notify_flags);
        print("System:%s Chassis:%s\r\n", robot_mode_str(state.mode), chassis_mode_str(state.chassis));
        if (state.mode == RobotMode::INIT) {
            // P/U/L 分别是 pitch、上 yaw、下 yaw；回中误差须各自小于 0.05 rad。
            print(
                "INIT: IMU=%d Online[P/U/L]=%d/%d/%d Enable=%d/%d/%d\r\n",
                dm_imu->EulerReady(),
                pitch_motor->IsOnline(),
                upper_yaw_motor->IsOnline(),
                lower_yaw_motor->IsOnline(),
                pitch_motor->IsEnable(),
                upper_yaw_motor->IsEnable(),
                lower_yaw_motor->IsEnable()
            );
            print(
                "INIT: Error[P/U/L]=%.3f/%.3f/%.3f\r\n",
                gimbal->getPitchByMotor(),
                gimbal->getUpperYawByMotor(),
                wrapc<float>(gimbal->getLowerYawByMotor(), -PI, PI)
            );
#ifdef HAS_REFEREE
            print(
                "INIT: RefereeGimbalPower=%d\r\n",
                referee_protocol != nullptr ? referee_protocol->robot_status.power_management_gimbal_output : 0
            );
#endif
        }
        print("Shoot Fric Mode:%s\r\n", friction_mode_str(state.friction));
        print("Shoot Mode:%s\r\n", shoot_mode_str(state.shoot));
        print("\r\n");

        controller::I6xState rc{};
        const bool usable = read_sbus(rc);
        print(
            "FS-i6X CH1-6: %d %d %d %d %d %d\r\n",
            rc.channels[0],
            rc.channels[1],
            rc.channels[2],
            rc.channels[3],
            rc.channels[4],
            rc.channels[5]
        );
        print(
            "SwA/B/C/D: %s %s %s %s usable=%d lost=%d failsafe=%d\r\n",
            controller::SwitchName(rc.sw_a),
            controller::SwitchName(rc.sw_b),
            controller::SwitchName(rc.sw_c),
            controller::SwitchName(rc.sw_d),
            usable,
            rc.frame_lost,
            rc.failsafe
        );
        print("AUTOAIM: %d\r\n", state.mode == RobotMode::AUTO);
        print("\r\n");

        // Chassis info
        print("Chassis speed %.3f %.3f %.3f\r\n", chassis_vx, chassis_vy, chassis_vt);
#if defined(HAS_REFEREE) || defined(HAS_MINIPC)
        if (referee_protocol != nullptr) {
            print(
                "Ref Chassis Power Limit: %u W Buffer: %u J\r\n",
                static_cast<unsigned int>(referee_protocol->robot_status.chassis_power_limit),
                static_cast<unsigned int>(referee_protocol->BufferEnergy())
            );
        }
#endif
#ifdef HAS_MINIPC
        if (minipc != nullptr) {
            print(
                "AUTOPILOT Target Vx%.3f Vy%.3f Wz%.3f\r\n",
                minipc->navigation.vx,
                minipc->navigation.vy,
                minipc->navigation.wz
            );
        }
#endif
        print("\r\n");
        osDelay(10);

        // Gimbal info
        print(
            "Gimbal target P%.3f Y%.3f\r\n",
            wrap<float>(gimbal->getPitchTarget() - gimbal_param->pitch_offset_, -PI, PI),
            wrap<float>(gimbal->getUpperYawTarget() - gimbal_param->upper_yaw_offset_, -PI, PI)
        );
        print("Yaw joints: upper %.3f lower %.3f\r\n", gimbal->getUpperYawByMotor(), gimbal->getLowerYawByMotor());
        print("INS Angle: P%.3f Y%.3f R %.3f\r\n", dm_imu->INS_angle[1], dm_imu->INS_angle[0], dm_imu->INS_angle[2]);
#ifdef HAS_MINIPC
        if (minipc != nullptr) {
            print(
                "AUTOAIM Target: P%.3f Y%.3f Shoot[%d]\r\n",
                minipc->aim.pitch,
                minipc->aim.yaw,
                minipc->aim.shoot
            );
        }
#endif
        print("\r\n");

        // Shoot info
#if defined(HAS_REFEREE) || defined(HAS_MINIPC)
        if (referee_protocol != nullptr) {
            print(
                "Bullet Speed: %.3f m/s Frequency: %u Hz\r\n",
                referee_protocol->shoot_data.initial_speed,
                static_cast<unsigned int>(referee_protocol->shoot_data.launching_frequency)
            );
            print(
                "Shooter Heat (17mm): %u/%u Cooling Rate: %u/s\r\n",
                static_cast<unsigned int>(referee_protocol->BarrelHeat17mm()),
                static_cast<unsigned int>(referee_protocol->robot_status.shooter_barrel_heat_limit),
                static_cast<unsigned int>(referee_protocol->robot_status.shooter_barrel_cooling_value)
            );
            print("\r\n");
        }
#endif

        // Online info
        print("Comm Stat:  ");
        print_enabled("FS-i6X", usable);
#if defined(HAS_REFEREE) || defined(HAS_MINIPC)
        print_enabled("Referee", referee_comm != nullptr && referee_comm->IsOnline());
#endif
        print("\r\n");

        print("Motor Stat: ");
        print_enabled("UpperYaw", upper_yaw_motor->IsOnline());
        print_enabled("LowerYaw", lower_yaw_motor->IsOnline());
        print_enabled("Pitch", pitch_motor->IsOnline());
        print("\r\n");
#if defined(HAS_REFEREE) || defined(HAS_MINIPC)
        print("Ref Pwr En: ");
        if (referee_protocol != nullptr) {
            print_enabled("Chassis", referee_protocol->robot_status.power_management_chassis_output);
            print_enabled("Gimbal", referee_protocol->robot_status.power_management_gimbal_output);
            print_enabled("Shooter", referee_protocol->robot_status.power_management_shooter_output);
        }
        print("\r\n");
#endif

        osDelay(100);
    }
}
