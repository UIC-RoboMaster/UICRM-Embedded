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

#include "shoot_task.h"

#include "shoot_data.h"
#include "Automata.h"

driver::Motor3508* flywheel_left = nullptr;
driver::Motor3508* flywheel_right = nullptr;

driver::Motor2006* steering_motor = nullptr;

const float MagCapacity = 9;

bool jam_notify_flags = false;

void jam_callback(void* args) {
    driver::Motor2006* motor = static_cast<driver::Motor2006*>(args);
    jam_notify_flags = true;
    float target = motor->GetTarget();
    if (target > motor->GetOutputShaftTheta()) {
        float prev_target = motor->GetTarget() - 2 * PI / MagCapacity;
        motor->SetTarget(prev_target);
    } else {
        float prev_target = motor->GetTarget() + 2 * PI / MagCapacity;
        motor->SetTarget(prev_target);
    }
}

osThreadId_t shootTaskHandle;

void UpdateShoot() {
    static uint32_t friction_started_ms = 0;
    static uint32_t consumed_single_sequence = robot.single_shot_sequence;
    static uint32_t previous_epoch = 0;

    // 摩擦轮：开启后加速 500 ms 即 READY，关闭或整车停用优先。
    // clang-format off
    auto off = TRANLOGIC { return !COMPONENT(0).get(); };
    static auto friction_aut = control::AutomataBuilder<FrictionMode>()
        .item<control::AutomataInputRaw>(bool{})     // 0：允许开启摩擦轮
        .item<control::AutomataInputRaw>(uint32_t{}) // 1：已加速时间，ms
        .transition<FrictionMode::PREPARING, FrictionMode::STOP>(off)
        .transition<FrictionMode::READY, FrictionMode::STOP>(off)
        .transition<FrictionMode::STOP, FrictionMode::PREPARING>(off, control::ReverseTag{})
        .transition<FrictionMode::PREPARING, FrictionMode::READY>(TRANLOGIC {
            return COMPONENT(1).get() >= 500; // 固定加速等待 500 ms
        })
        .build<FrictionMode::STOP>();
    // clang-format on

    const RobotState state = robot;
    bool shoot_en = robot_running(state) && dm_imu->EulerReady() && steering_motor->IsOnline() &&
                    flywheel_left->IsOnline() && flywheel_right->IsOnline();
#ifdef HAS_REFEREE
    shoot_en = shoot_en &&
               (referee_protocol != nullptr && referee_protocol->robot_status.power_management_shooter_output != 0);
#endif
    if (robot.friction == FrictionMode::STOP)
        friction_started_ms = HAL_GetTick();
    friction_aut.input(std::make_tuple(shoot_en && state.friction_requested, HAL_GetTick() - friction_started_ms));
    robot.friction = friction_aut.state();

    if (!shoot_en) {
        kill_shoot();
        consumed_single_sequence = state.single_shot_sequence;
        previous_epoch = state.control_epoch;
        return;
    }

    if (!steering_motor->IsEnable() || state.control_epoch != previous_epoch)
        steering_motor->Hold(true);
    previous_epoch = state.control_epoch;

    const float flywheel_target = state.friction_requested ? seer::kFrictionTargetSpeed : 0;
    flywheel_left->SetTarget(flywheel_target);
    flywheel_right->SetTarget(flywheel_target);
    if (!steering_motor->IsEnable())
        steering_motor->Enable();
    if (!flywheel_left->IsEnable())
        flywheel_left->Enable();
    if (!flywheel_right->IsEnable())
        flywheel_right->Enable();

    // 等待期间每周期仍处理关闭和停用，不用一次 osDelay(500) 阻塞任务。
    if (robot.friction != FrictionMode::READY) {
        steering_motor->Hold(true);
        consumed_single_sequence = state.single_shot_sequence;
        return;
    }
    switch (state.shoot) {
        case ShootMode::SINGLE:
            if (consumed_single_sequence != state.single_shot_sequence && steering_motor->IsHolding()) {
                steering_motor->SetTarget(steering_motor->GetTarget() + 2 * PI / MagCapacity, true);
                consumed_single_sequence = state.single_shot_sequence;
            }
            break;
        case ShootMode::BURST:
            consumed_single_sequence = state.single_shot_sequence;
            steering_motor->SetTarget(steering_motor->GetTarget() + 2 * PI / MagCapacity, true);
            break;
        case ShootMode::STOP:
            consumed_single_sequence = state.single_shot_sequence;
            steering_motor->Hold(true);
            break;
    }
}

void shootTask(void* arg) {
    UNUSED(arg);
    kill_shoot();
    osDelay(1000);
    while (true) {
        UpdateShoot();
        osDelay(SHOOT_OS_DELAY);
    }
}
void init_shoot() {
    flywheel_left = new driver::Motor3508(can2, left_flywheel_id);
    flywheel_right = new driver::Motor3508(can2, right_flywheel_id);

    flywheel_left->SetTransmissionRatio(1);
    flywheel_right->SetTransmissionRatio(1);

    flywheel_left->ReInitPID(flywheel_omega_pid_init, driver::DjiMotorBase::OMEGA);
    flywheel_left->SetMode(driver::DjiMotorBase::OMEGA);
    flywheel_right->ReInitPID(flywheel_omega_pid_init, driver::DjiMotorBase::OMEGA);
    flywheel_right->SetMode(driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::INVERTED);

    steering_motor = new driver::Motor2006(can2, steering_id);
    steering_motor->SetTransmissionRatio(36);
    steering_motor->ReInitPID(steering_theta_pid_init, driver::DjiMotorBase::THETA);
    steering_motor->ReInitPID(steering_omega_pid_init, driver::DjiMotorBase::OMEGA);
    steering_motor->SetMode(driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA);

    steering_motor->RegisterErrorCallback(jam_callback, steering_motor);
    kill_shoot();
}

void kill_shoot() {
    steering_motor->Disable();
    flywheel_left->Disable();
    flywheel_right->Disable();
}
