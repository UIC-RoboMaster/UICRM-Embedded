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
 # useful, but WITHOUT ANY WARRANTY; without even the       #
 # implied warranty of MERCHANTABILITY or FITNESS FOR A     #
 # PARTICULAR PURPOSE.  See the GNU General Public License  #
 # for more details.                                        #
 #                                                          #
 # You should have received a copy of the GNU General       #
 # Public License along with this program.  If not, see     #
 # <https://www.gnu.org/licenses/>.                         #
 ###########################################################*/

#include "gimbal_task.h"

#include "lock_task.h"

osThreadId_t gimbalTaskHandle;

driver::DMMotor4310* pitch_motor = nullptr;
driver::DMMotor4310* yaw_motor = nullptr;
control::Gimbal* gimbal = nullptr;
control::gimbal_data_t* gimbal_param = nullptr;
control::gimbal_t gimbal_data;

namespace {
    constexpr float kYawHomeTolerance = 0.5f * PI / 180.0f;
}

void init_gimbal() {
    pitch_motor =
        new driver::DMMotor4310(can2, gimbal_cfg.pitch.master_id, gimbal_cfg.pitch.id, driver::DmControlMode::MIT);
    pitch_motor->SetRange(gimbal_cfg.pitch.pmax, gimbal_cfg.pitch.vmax, gimbal_cfg.pitch.tmax);
    pitch_motor->Disable();
    pitch_motor->SetMitParams(0.0f, 0.0f, gimbal_cfg.pitch.kd, 0.0f);

    yaw_motor =
        new driver::DMMotor4310(can1, gimbal_cfg.yaw.master_id, gimbal_cfg.yaw.id, driver::DmControlMode::POS_VEL);
    yaw_motor->SetMode(driver::DmControlMode::POS_VEL);
    yaw_motor->Disable();
    yaw_motor->SetTarget(0.0f);
    yaw_motor->SetPosParams(gimbal_cfg.home_speed);

    init_lock();

    gimbal_data.pitch_motor = pitch_motor;
    gimbal_data.yaw_motor = yaw_motor;
    gimbal_data.data = gimbal_init_data;
    gimbal = new control::Gimbal(gimbal_data);
    gimbal_param = gimbal->GetData();
}

void gimbalTask(void* arg) {
    UNUSED(arg);
    osDelay(1200);

    // Pitch 先读绝对角，再接入 MIT 位置增益，避免目标突跳。
    pitch_motor->Enable();
    while (!pitch_motor->IsOnline()) {
        osDelay(1);
    }
    float pitch_home = pitch_motor->GetTheta();
    pitch_motor->SetTarget(pitch_home);
    pitch_motor->SetMitParams(0.0f, gimbal_cfg.pitch.kp, gimbal_cfg.pitch.kd, 0.0f);
    while (pitch_home != 0.0f) {
        osDelay(1);
        const float step = gimbal_cfg.home_speed * 0.001f;
        pitch_home -= clip<float>(pitch_home, -step, step);
        pitch_motor->SetTarget(pitch_home);
    }
    yaw_motor->Enable();
    while (!yaw_motor->IsOnline() || fabsf(yaw_motor->GetTheta()) > kYawHomeTolerance) {
        yaw_motor->SetTarget(0.0f);
        yaw_motor->SetPosParams(gimbal_cfg.home_speed);
        osDelay(1);
    }
    yaw_motor->SetTarget(0.0f);
    yaw_motor->SetPosParams(gimbal_cfg.yaw.max_speed);

    lock_register_callback();

    float pitch_target = 0.0f;
    float yaw_target = 0.0f;
    uint32_t last_ms = HAL_GetTick();
    while (true) {
        osDelay(1);
        const uint32_t now = HAL_GetTick();
        const float dt = 0.001f * (now - last_ms);
        last_ms = now;

        controller::I6xState rc{};
        const bool control_enabled = robot_running(robot) && read_sbus(rc);
        const bool yaw_online = control_enabled && yaw_motor->IsOnline();
        const bool pitch_online = control_enabled && pitch_motor->IsOnline();
        if (yaw_online) {
            const int16_t stick = rc.channels[3];
            yaw_target +=
                gimbal_cfg.yaw.sign * (stick / 660.0f) * gimbal_cfg.yaw.speed * dt;
            yaw_target = clip<float>(yaw_target, -yaw_motor->GetAngleMax(), yaw_motor->GetAngleMax());
            yaw_motor->SetTarget(yaw_target);
            yaw_motor->SetPosParams(gimbal_cfg.yaw.max_speed);
        } else {
            yaw_target = 0.0f;
            yaw_motor->SetTarget(yaw_target);
            yaw_motor->SetPosParams(gimbal_cfg.home_speed);
        }
        if (!pitch_online)
            continue;
        pitch_target +=
            gimbal_cfg.pitch.sign * (rc.channels[2] / 660.0f) * gimbal_cfg.pitch.speed * dt;
        pitch_target = clip<float>(pitch_target, -gimbal_param->pitch_max_, gimbal_param->pitch_max_);
        pitch_motor->SetTarget(pitch_target);
    }
}
