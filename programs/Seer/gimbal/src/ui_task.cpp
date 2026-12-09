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

#include "ui_task.h"

osThreadId_t uiTaskHandle;
communication::UserInterface* UI = nullptr;
communication::ChassisGUI* chassisGUI = nullptr;
communication::CrossairGUI* crossairGui = nullptr;
communication::GimbalGUI* gimbalGUI = nullptr;
communication::CapGUI* batteryGUI = nullptr;
communication::StringGUI* modeGUI = nullptr;
communication::StringGUI* wheelGUI = nullptr;
communication::StringGUI* boostGUI = nullptr;
communication::StringGUI* shootUnlockGUI = nullptr;
communication::DiagGUI* diagGUI = nullptr;

void UI_Delay(uint32_t delay) {
    osDelay(delay);
}

void uiTask(void* arg) {
    UNUSED(arg);

    osDelay(1500);
    while (!robot_running(robot)) {
        osDelay(UI_OS_DELAY);
    }
    while (!referee->IsOnline()) {
        osDelay(UI_OS_DELAY);
    }
    UI->SetID(referee->game_robot_status.robot_id);
    osDelay(UI_OS_DELAY);

    communication::graphic_data_t graphEmpty1;
    UI->CircleDraw(&graphEmpty1, "E1", UI_Graph_Del, 0, UI_Color_Green, 0, 0, 0, 0);
    communication::graphic_data_t graphEmpty2;
    UI->CircleDraw(&graphEmpty2, "E2", UI_Graph_Del, 0, UI_Color_Green, 0, 0, 0, 0);

    // Initialize chassis GUI
    chassisGUI = new communication::ChassisGUI(UI);
    osDelay(110);
    chassisGUI->Init2();
    osDelay(110);
    // Initialize crosshair GUI
    crossairGui = new communication::CrossairGUI(UI, 988, 540, -70, -540, -540, -540, -540, -84);
    osDelay(110);

    // Initialize supercapacitor GUI
    char batteryStr[15] = "BATTERY";
    batteryGUI = new communication::CapGUI(UI, batteryStr);
    osDelay(110);
    batteryGUI->InitName();
    osDelay(110);

    // Initialize Gimbal GUI
    gimbalGUI = new communication::GimbalGUI(UI);
    osDelay(110);
    gimbalGUI->Init2();
    osDelay(110);

    // Initialize self-diagnosis GUI
    char diagStr[29] = "";
    diagGUI = new communication::DiagGUI(UI);

    osDelay(110);
    // Initialize current mode GUI
    char followModeStr[15] = "FOLLOW MODE";
    int8_t modeColor = UI_Color_Orange;
    modeGUI = new communication::StringGUI(UI, followModeStr, 810, 120, modeColor, 30);
    // Initialize flywheel status GUI
    char wheelOnStr[15] = "FLYWHEEL ON";
    char wheelOffStr[15] = "FLYWHEEL OFF";
    wheelGUI = new communication::StringGUI(UI, wheelOffStr, 1500, 430, UI_Color_Pink);
    char boostModeStr[15] = "BOOST!";
    char boostOffStr[15] = " ";
    boostGUI = new communication::StringGUI(UI, boostOffStr, 870, 630, UI_Color_Pink, 30);
    // osDelay(110);
    char shootUnlockStr[15] = "UNLOCK";
    char shootLockStr[15] = "       ";
    shootUnlockGUI = new communication::StringGUI(UI, shootLockStr, 870, 510, UI_Color_Pink, 30);

    modeGUI->Init();
    osDelay(110);
    wheelGUI->Init();
    osDelay(110);
    boostGUI->Init();
    osDelay(110);
    shootUnlockGUI->Init();
    osDelay(110);
    modeGUI->InitString();
    osDelay(110);
    wheelGUI->InitString();
    osDelay(110);
    boostGUI->InitString();
    osDelay(110);
    shootUnlockGUI->InitString();
    float relative_angle = 0;
    float pitch_angle = 0;
    float power_percent = 1;
    RobotMode last_mode = RobotMode::STOP;
    ChassisMode last_chassis = ChassisMode::STOP;
    FrictionMode last_fric_mode = FrictionMode::STOP;
    BoolEdgeDetector* boostEdgeDetector = new BoolEdgeDetector(false);
    BoolEdgeDetector* turboShootDetector = new BoolEdgeDetector(false);
    BoolEdgeDetector* c_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* v_edge = new BoolEdgeDetector(false);

    BoolEdgeDetector* fl_motor_check_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* fr_motor_check_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* bl_motor_check_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* br_motor_check_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* yaw_motor_check_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* pitch_motor_check_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* steer_motor_check_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* sbus_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* imu_ready_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* imu_offline_edge = new BoolEdgeDetector(false);
    BoolEdgeDetector* shoot_jam_edge = new BoolEdgeDetector(false);
    while (true) {
        const RobotState state = robot;
        // Update chassis GUI
        relative_angle = wrap<float>(gimbal->getUpperYawByMotor() + gimbal->getLowerYawByMotor(), -PI, PI);
        pitch_angle = pitch_motor->GetThetaDelta(gimbal_param->pitch_offset_);
        chassisGUI->Update(chassis_vx / chassis_vx_max, chassis_vy / chassis_vy_max, relative_angle);
        osDelay(UI_OS_DELAY);

        power_percent = battery_vol->GetBatteryPercentage();

        batteryGUI->Update(power_percent);
        osDelay(UI_OS_DELAY);

        // Update Gimbal GUI
        gimbalGUI->Update(pitch_diff * 200, -yaw_diff * 200, pitch_angle, relative_angle, dm_imu->EulerReady());
        osDelay(UI_OS_DELAY);

        // Update current mode GUI
        if (state.mode != last_mode || state.chassis != last_chassis) {
            char modeStr[30];
            switch (state.mode) {
                case RobotMode::STOP:
                    strcpy(modeStr, "STOP MODE     ");
                    modeColor = UI_Color_Purplish_red;
                    break;
                case RobotMode::INIT:
                    strcpy(modeStr, "INIT MODE     ");
                    modeColor = UI_Color_Orange;
                    break;
                case RobotMode::FAULT:
                    strcpy(modeStr, "FAULT MODE    ");
                    modeColor = UI_Color_Purplish_red;
                    break;
                case RobotMode::MANUAL:
                    strcpy(modeStr, state.chassis == ChassisMode::SPIN ? "MANUAL SPIN   " : "MANUAL FOLLOW ");
                    modeColor = UI_Color_Green;
                    break;
                case RobotMode::AUTO:
                    strcpy(modeStr, "AUTO MODE     ");
                    modeColor = UI_Color_Green;
                    break;
                default:
                    strcpy(modeStr, "UNKNOWN MODE   ");
                    modeColor = UI_Color_Purplish_red;
                    break;
            }

            modeGUI->Update(modeStr, modeColor);
            osDelay(UI_OS_DELAY);
        }

        // Update wheel status GUI
        if (last_fric_mode != state.friction) {
            char* wheelStr = state.friction == FrictionMode::READY ? wheelOnStr : wheelOffStr;
            uint32_t wheelColor = state.friction == FrictionMode::READY ? UI_Color_Pink : UI_Color_Green;
            wheelGUI->Update(wheelStr, wheelColor);
            osDelay(UI_OS_DELAY);
        }
        boostEdgeDetector->input(chassis_boost_flag);
        if (boostEdgeDetector->edge()) {
            char* boostStr = chassis_boost_flag ? boostModeStr : boostOffStr;
            boostGUI->Update(boostStr, UI_Color_Pink);
            osDelay(UI_OS_DELAY);
        }
        turboShootDetector->input(turbo_shoot);
        if (turboShootDetector->edge()) {
            char* turboshootstr = turbo_shoot ? shootUnlockStr : shootLockStr;
            shootUnlockGUI->Update(turboshootstr, UI_Color_Pink);
            osDelay(UI_OS_DELAY);
        }
        last_mode = state.mode;
        last_chassis = state.chassis;
        last_fric_mode = state.friction;

        // Update self-diagnosis messages
        {
            fl_motor_check_edge->input(true);
            fr_motor_check_edge->input(true);
            bl_motor_check_edge->input(true);
            br_motor_check_edge->input(true);
            yaw_motor_check_edge->input(upper_yaw_motor->IsOnline() && lower_yaw_motor->IsOnline());
            pitch_motor_check_edge->input(pitch_motor->IsOnline());
            // steer_motor_check_edge->input(steering_motor->IsOnline());
            controller::I6xState rc{};
            sbus_edge->input(read_sbus(rc));
            imu_ready_edge->input(dm_imu->EulerReady());
            imu_offline_edge->input(!dm_imu->EulerReady());
            shoot_jam_edge->input(jam_notify_flags);
            if (fl_motor_check_edge->negEdge()) {
                strcpy(diagStr, "FL MOTOR OFFLINE     ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
            if (fr_motor_check_edge->negEdge()) {
                strcpy(diagStr, "FR MOTOR OFFLINE     ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
            if (bl_motor_check_edge->negEdge()) {
                strcpy(diagStr, "BL MOTOR OFFLINE     ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
            if (br_motor_check_edge->negEdge()) {
                strcpy(diagStr, "BR MOTOR OFFLINE     ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
            if (yaw_motor_check_edge->negEdge()) {
                strcpy(diagStr, "YAW MOTOR OFFLINE    ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
            if (pitch_motor_check_edge->negEdge()) {
                strcpy(diagStr, "PITCH MOTOR OFFLINE  ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
            if (steer_motor_check_edge->negEdge()) {
                strcpy(diagStr, "STEER MOTOR OFFLINE  ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
            if (sbus_edge->negEdge()) {
                strcpy(diagStr, "SBUS OFFLINE         ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
            if (imu_ready_edge->posEdge()) {
                strcpy(diagStr, "IMU ATTITUDE READY ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Green);
            }
            if (imu_offline_edge->posEdge()) {
                strcpy(diagStr, "IMU ATTITUDE LOST  ");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
            if (shoot_jam_edge->posEdge()) {
                jam_notify_flags = false;
                strcpy(diagStr, "STEER JAM");
                diagGUI->Update(diagStr, UI_Delay, UI_Color_Pink);
            }
        }

        // clear self-diagnosis messages
        controller::I6xState rc{};
        controller::RefereeRcFrame vt13{};
        const bool use_vt13 = !read_sbus(rc) && read_refereerc(vt13);
        v_edge->input(use_vt13 && vt13.keyboard.bit.V);

        if (v_edge->posEdge()) {
            osDelay(110);
            chassisGUI->Delete2();
            osDelay(110);
            chassisGUI->Delete();
            osDelay(110);
            gimbalGUI->Delete2();
            osDelay(110);
            gimbalGUI->Delete();
            osDelay(110);
            crossairGui->Delete();
            osDelay(110);
            batteryGUI->DeleteName();
            osDelay(110);
            batteryGUI->Delete();
            osDelay(110);
            modeGUI->Init();
            osDelay(110);
            wheelGUI->Init();
            osDelay(110);
            boostGUI->Init();
            osDelay(110);
            shootUnlockGUI->Init();
            osDelay(110);
            modeGUI->InitString();
            osDelay(110);
            wheelGUI->InitString();
            osDelay(110);
            boostGUI->InitString();
            osDelay(110);
            shootUnlockGUI->Init();
            osDelay(110);
            diagGUI->Clear(UI_Delay);
            osDelay(110);
            chassisGUI->Init();
            osDelay(110);
            chassisGUI->Init2();
            osDelay(110);
            gimbalGUI->Init();
            osDelay(110);
            gimbalGUI->Init2();
            osDelay(110);
            crossairGui->Init();
            osDelay(110);
            batteryGUI->Init();
            osDelay(110);
            batteryGUI->InitName();
            osDelay(110);
            modeGUI->Init();
            osDelay(110);
            wheelGUI->Init();
            osDelay(110);
            boostGUI->Init();
            osDelay(110);
            modeGUI->InitString();
            osDelay(110);
            wheelGUI->InitString();
            osDelay(110);
            boostGUI->InitString();
            osDelay(110);
            modeGUI->InitString();
            osDelay(110);
            wheelGUI->InitString();
            osDelay(110);
            boostGUI->InitString();
            osDelay(110);
            continue;
        }
        c_edge->input(use_vt13 && vt13.keyboard.bit.C);
        if (c_edge->posEdge()) {
            diagGUI->Clear(UI_Delay);
        }
    }
}

void init_ui() {
    UI = new communication::UserInterface(referee_uart, referee);
}
