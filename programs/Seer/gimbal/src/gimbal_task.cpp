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

#include "gimbal_task.h"

#include "bsp_os.h"
#include "chassis_task.h"
#include "utils.h"
#ifdef HAS_MINIPC
#include "minipc_task.h"
#endif

osThreadId_t gimbalTaskHandle;

driver::Motor6020* pitch_motor = nullptr;
driver::Motor6020* upper_yaw_motor = nullptr;
driver::Motor6020* lower_yaw_motor = nullptr;

control::Gimbal_DoubleYaw* gimbal = nullptr;
control::gimbal_DoubleYaw_data_t* gimbal_param = nullptr;

// 本周期手动角度增量，同时供 UI 显示；绝对目标由双 yaw 组件保存。
float pitch_diff, yaw_diff;

void gimbalTask(void* arg) {
    UNUSED(arg);

    pitch_motor->Disable();
    upper_yaw_motor->Disable();
    lower_yaw_motor->Disable();

    osDelay(100);
    // 只保留模式切换序号：用于在进入手动/自动的首个周期重建绝对目标。
    uint32_t previous_epoch = 0;

    while (true) {
        const RobotState state = robot;
        const bool initializing = state.mode == RobotMode::INIT;
        bool gimbal_enable = (initializing || robot_running(state)) && (initializing || dm_imu->EulerReady());
        // 临时排查 INIT：注释云台电机在线检查。
        //    && pitch_motor->IsOnline() && upper_yaw_motor->IsOnline() && lower_yaw_motor->IsOnline();
#ifdef HAS_REFEREE
        gimbal_enable = gimbal_enable && (referee_protocol != nullptr &&
                                          referee_protocol->robot_status.power_management_gimbal_output != 0);
#endif
        if (!gimbal_enable) {
            kill_gimbal();
            osDelay(GIMBAL_OS_DELAY);
            continue;
        }

        // 进入手动/自动的首个周期用实测姿态重建绝对目标，避免沿用旧目标造成突跳。
        // 失能恢复的第一帧也走这里，所以本判断之前不放任何赋值。
        const bool mode_changed = state.control_epoch != previous_epoch;
        previous_epoch = state.control_epoch;
        if (mode_changed && !initializing)
            gimbal->TargetAbs(dm_imu->INS_angle[1], dm_imu->INS_angle[0]);

        if (!pitch_motor->IsEnable())
            pitch_motor->Enable();
        if (!upper_yaw_motor->IsEnable())
            upper_yaw_motor->Enable();
        if (!lower_yaw_motor->IsEnable())
            lower_yaw_motor->Enable();

        if (initializing) {
            // 回中时长由 remote_task 计时；这里每周期重设机械零点，不保存进度。
            gimbal->Recenter();
            osDelay(GIMBAL_OS_DELAY);
            continue;
        }

        controller::I6xState rc{};
        controller::RefereeRcFrame vt13{};
        if (read_sbus(rc)) {
            // i6X CH3/4 are left Y/X.
            pitch_diff = -rc.channels[2] / 18000.0 / 7.0;
            yaw_diff = -rc.channels[3] / 18000.0 / 7.0;
        } else if (read_refereerc(vt13)) {
            pitch_diff = vt13.mouse.y / 32767.0 * 7.5 / 7.0;
            yaw_diff = -vt13.mouse.x / 32767.0 * 7.5 / 7.0;
        } else {
            pitch_diff = 0;
            yaw_diff = 0;
        }

        // 原地处理手动输入增量，保留原有的限幅与环绕顺序。
        pitch_diff = clip<float>(pitch_diff, -gimbal_param->pitch_max_, gimbal_param->pitch_max_);
        // 输入是朝向增量，小 yaw 的 ±90° 是关节限位，由双 yaw 组件协调。
        yaw_diff = wrap<float>(yaw_diff, -PI, PI);

        pitch_diff = clip<float>(pitch_diff, -PI, PI);
        yaw_diff = wrap<float>(yaw_diff, -PI, PI);

        if (state.mode == RobotMode::AUTO) {
#ifdef HAS_MINIPC
            host::host_aim_cmd_t autoaim{};
            if (read_autoaim(autoaim))
                gimbal->TargetAbs(autoaim.pitch, autoaim.yaw);
#endif
            // MiniPC owns target handling; stale commands leave the last target.
        } else {
            gimbal->TargetRel(pitch_diff, yaw_diff);
        }

        gimbal->UpdateIMU(dm_imu->INS_angle[1], dm_imu->INS_angle[0]);

        // 抵消底盘和大 yaw 转动带来的影响。
        control::chassis_state chassis{};
        const bool valid = get_chassis_feedback(chassis);
        // lower_yaw_motor->SetSpeedFeedforward(chassis.feedback_vt * 10);
        gimbal->UpdateYawFeedforward(chassis.feedback_vt, valid);

        osDelay(GIMBAL_OS_DELAY);
    }
}

void init_gimbal() {
    pitch_motor = new driver::Motor6020(can2, pitch_id);
    pitch_motor->Disable();
    upper_yaw_motor = new driver::Motor6020(can2, upper_yaw_id);
    upper_yaw_motor->Disable();
    lower_yaw_motor = new driver::Motor6020(can1, lower_yaw_id);
    lower_yaw_motor->Disable();

    pitch_motor->SetTransmissionRatio(1);
    pitch_motor->ReInitPID(pitch_theta_pid_init, driver::DjiMotorBase::THETA);
    pitch_motor->ReInitPID(pitch_omega_pid_init, driver::DjiMotorBase::OMEGA);
    pitch_motor->SetMode(driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::ABSOLUTE);

    // 小 yaw
    upper_yaw_motor->SetTransmissionRatio(1);
    upper_yaw_motor->ReInitPID(upper_yaw_omega_pid_init, driver::DjiMotorBase::OMEGA);
    upper_yaw_motor->ReInitPID(upper_yaw_theta_pid_init, driver::DjiMotorBase::THETA);
    upper_yaw_motor->SetMode(
        driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::ABSOLUTE
    );

    // 大 yaw
    lower_yaw_motor->SetTransmissionRatio(1);
    lower_yaw_motor->ReInitPID(lower_yaw_omega_pid_init, driver::DjiMotorBase::OMEGA);
    lower_yaw_motor->ReInitPID(lower_yaw_theta_pid_init, driver::DjiMotorBase::THETA);
    lower_yaw_motor->SetMode(
        driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA | driver::DjiMotorBase::ABSOLUTE
    );

    // 初始化云台对象
    control::gimbal_DoubleYaw_t gimbal_data;
    gimbal_data.pitch_motor = pitch_motor;
    gimbal_data.upper_yaw_motor = upper_yaw_motor;
    gimbal_data.lower_yaw_motor = lower_yaw_motor;
    gimbal_data.data = gimbal_init_data;
    gimbal = new control::Gimbal_DoubleYaw(gimbal_data);
    gimbal_param = gimbal->GetData();
}
void kill_gimbal() {
    gimbal->ResetYawFeedforward();
    upper_yaw_motor->Disable();
    lower_yaw_motor->Disable();
    pitch_motor->Disable();
}
