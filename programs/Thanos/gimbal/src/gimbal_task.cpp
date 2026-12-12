// Copyright (c) 2026. BNU-HKBU UIC RoboMaster
//
// This program is free software: you can redistribute it
// and/or modify it under the terms of the GNU General
// Public License as published by the Free Software
// Foundation, either version 3 of the License, or (at
// your option) any later version.
//
// This program is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY; without even
// the implied warranty of MERCHANTABILITY or FITNESS
// FOR A PARTICULAR PURPOSE.  See the GNU General
// Public License for more details.
//
// You should have received a copy of the GNU General
// Public License along with this program.  If not, see
// <https://www.gnu.org/licenses/>.
#include "gimbal_task.h"

#include "chassis_task.h"
#include "dbus.h"

osThreadId_t gimbalTaskHandle;

driver::DMMotor4310* pitch_motor = nullptr;
driver::DMMotor4310* yaw_motor = nullptr;
control::Gimbal* gimbal = nullptr;
control::gimbal_data_t* gimbal_param = nullptr;
float pitch_diff, yaw_diff;
float pitch_curr, yaw_curr;
float pitch_target, yaw_target;

control::gimbal_t gimbal_data;

// 当前装配状态，运行时可热切换
static GimbalLoadState gimbal_load_state = GimbalLoadState::WithoutBarrel;

static const gimbal_pid_params_t& gimbal_pid_params(GimbalLoadState state) {
    return state == GimbalLoadState::WithBarrel ? WithBarrel : WithoutBarrel;
}

/** @brief 把当前装配状态对应的一套 PID 参数下发给 pitch 电机 */
static void gimbalApplyLoadState() {
    if (pitch_motor == nullptr) {
        return;
    }
    const gimbal_pid_params_t& pid = gimbal_pid_params(gimbal_load_state);
    pitch_motor->SetMitParams(0.0f, pid.pitch_kp, pid.pitch_kd, pid.pitch_t_ff);
}

void gimbalSetLoadState(GimbalLoadState state) {
    if (state == gimbal_load_state) {
        return;
    }
    gimbal_load_state = state;
    gimbalApplyLoadState();
}

GimbalLoadState gimbalGetLoadState() {
    return gimbal_load_state;
}

void check_kill();

void gimbalTask(void* arg) {
    UNUSED(arg);
    // 任务启动时先关掉两个电机，然后等待遥控器连接
    pitch_motor->Disable();
    yaw_motor->Disable();
    osDelay(1500);

    // 遥控器连接后等待一段时间，等云台完全复位
    int i;
    for (i = 0; i < 1500; i++) {
        check_kill();
        gimbal->TargetAbs(0, 0);
        gimbal->Update();
        osDelay(1);
    }

    // 云台复位完成后，播放一段音乐，代表开始校准陀螺仪
    // 校准陀螺仪会对陀螺仪进行2000次的读取，然后取平均值作为校准值
    // buzzer->SingTone(bsp::BuzzerNote::La6M);
    Buzzer_Sing(driver::songs::SingCaliStart);
    //    reset_yaw();
    imu->Calibrate();
    i = 0;
    while (!imu->CaliDone()) {
        gimbal->TargetAbs(0, 0);
        gimbal->Update();
        osDelay(1);
        ++i;
    }
    // 校准完成后播放一段音乐
    Buzzer_Sing(driver::songs::SingCaliDone);
    osDelay(100);

    // 初始化当前陀螺仪角度、遥控器输入转换的角度、目标角度
    float pitch_ratio, yaw_ratio;
    pitch_curr = -imu->INS_angle[1];
    yaw_curr = imu->INS_angle[0];
    // pitch_curr = witimu->INS_angle[0];
    // yaw_curr = wrap<float>(witimu->INS_angle[2]-yaw_offset, -PI, PI);
    // float pitch_target, yaw_target;

    while (true) {
        controller::DbusFrame dbus_state{};
        dbus->GetState(dbus_state);
        controller::RefereeRcFrame refereerc_state{};
        if (refereerc != nullptr) {
            refereerc->GetState(refereerc_state);
        }

        // 如果遥控器处于关闭状态，关闭两个电机
        check_kill();

        // 获取当前陀螺仪角度
        pitch_curr = -imu->INS_angle[1];  // 取反为“下正”，与 DM pitch 电机正方向一致
        yaw_curr = imu->INS_angle[0];
        //        pitch_curr = witimu->INS_angle[0];
        //        yaw_curr = wrap<float>(witimu->INS_angle[2]-yaw_offset, -PI, PI);
        //    if (dbus_state.right_switch == controller::ThreePositionSwitch::Up) {
        //      gimbal->TargetAbs(0, 0);
        //      gimbal->Update();
        //      pitch_target = pitch_curr;
        //      yaw_target = yaw_curr;
        //      control::DjiMotorBase::TransmitOutput(gimbal_motors, 3);
        //      osDelay(1);
        //      continue;
        //    }
        // 如果遥控器处于开机状态，优先使用遥控器输入，否则使用裁判系统图传输入
        const float mouse_ratio = 0.5;
        const float remote_ratio = 0.005;

        const bool vt13_c_mode =
            (refereerc != nullptr) && refereerc->IsOnline() && (refereerc_state.mode == controller::RefereeRcMode::C);

        if (dbus->IsOnline()) {
            if (dbus_state.mouse.x != 0 || dbus_state.mouse.y != 0) {
                pitch_ratio = (float)dbus_state.mouse.y / 32767.0 * mouse_ratio;
                yaw_ratio = (float)dbus_state.mouse.x / 32767.0 * mouse_ratio;
            } else {
                pitch_ratio = (float)dbus_state.channels[3] / 660.0f * remote_ratio;
                yaw_ratio = (float)dbus_state.channels[2] / 660.0f * remote_ratio;
            }
        } else if (vt13_c_mode) {
            // DBUS离线时使用VT13：优先摇杆，否则鼠标
            if (refereerc_state.channels[3] != 0 || refereerc_state.channels[2] != 0) {
                pitch_ratio = (float)(refereerc_state.channels[2]) / 660.0f / 18000.0 * 660.0 / 7.0;
                yaw_ratio = (float)(refereerc_state.channels[3]) / 660.0f / 18000.0 * 660.0 / 7.0;
            } else {
                pitch_ratio = -refereerc_state.mouse.y / 32767.0 * 7.5 / 7.0;
                yaw_ratio = refereerc_state.mouse.x / 32767.0 * 7.5 / 7.0;
            }
        } else {
            pitch_ratio = 0;
            yaw_ratio = 0;
        }

        // 根据遥控器输入计算目标角度，并且进行限幅
        // pitch 取反：遥控器/鼠标向上为正，转成“下正”目标以匹配电机
        pitch_target = -pitch_ratio;
        // clip<float>(pitch_ratio,-gimbal_param->pitch_max_, gimbal_param->pitch_max_);
        yaw_target = wrap<float>(yaw_ratio, -gimbal_param->yaw_max_, gimbal_param->yaw_max_);

        // pitch_diff
        // yaw_diff
        //
        //        if (-0.005 < pitch_diff && pitch_diff < 0.005) {
        //            pitch_diff = 0;
        //        }

        // 小陀螺旋转前馈，需要根据车况不同进行标定
        const float offset_ratio = 0.05;
        const float offset_filter_ratio = 0.02;
        static float speed_offset = 0;
        speed_offset = (chassis_vt * offset_ratio) * offset_filter_ratio + speed_offset * (1 - offset_filter_ratio);
        // TODO(user): DM POS_VEL 模式没有独立的电流/力矩前馈，这里用期望速度承载小陀螺前馈，需实测确认
        yaw_motor->SetPosParams(speed_offset);
        switch (remote_mode) {
            case REMOTE_MODE_SPIN:
            case REMOTE_MODE_FOLLOW:
                gimbal->TargetRel(pitch_target, yaw_target);
                gimbal->UpdateIMU(pitch_curr, yaw_curr);
                break;
            case REMOTE_MODE_ADVANCED:
                // 如果是高级模式，将电机获取的云台当前角度作为参考系
                gimbal->TargetRel(pitch_diff, yaw_diff);
                gimbal->Update();
                break;
                // case REMOTE_MODE_AUTOAIM:
                //
                //     gimbal->TargetReal(minipc->target_angle.target_pitch,
                //                        minipc->target_angle.target_yaw);
                //     gimbal->Update();
                //     break;
                // gimbal->UpdateIMU(pitch_curr, yaw_curr);
                // break;
            default:
                break;
        }

        osDelay(GIMBAL_OS_DELAY);
    }
}

void init_gimbal() {
    // 云台改用达妙电机：pitch 为 J4340（MIT 模式），yaw 为 J4310（位置速度模式）。
    // 两者驱动一致，均使用 DMMotor4310 类。
    // 达妙电机的控制环在驱动内部完成，PID/量程由 dmtool 上位机设定，这里只设置模式与运行参数。
    // @note DM 反馈角度为 ±PMAX 的绝对值（不是 DJI 的 0~2π），云台零点需先用 SetZeroPos 在上位机标定。

    /**
     * pitch motor (J4340，驱动与 J4310 一致，直接用 DMMotor4310)
     */
    // TODO(user): master_id / motor_can_id 为占位值，请按 dmtool 实际配置修改
    pitch_motor = new driver::DMMotor4310(can2, 0x0, 0x1, driver::DmControlMode::MIT);
    // 按当前装配状态下发对应的一套电机 PID 参数，运行时可通过 gimbalSetLoadState() 热切换
    gimbalApplyLoadState();

    /**
     * yaw motor (J4310, POS_VEL)
     */
    // TODO(user): master_id / motor_can_id 为占位值，请按 dmtool 实际配置修改
    constexpr auto yaw_mode = driver::DmControlMode::POS_VEL;
    yaw_motor = new driver::DMMotor4310(can1, 0x0, 0x1, yaw_mode);
    // 当前驱动的构造函数不加模式偏移；仅调用一次，使 CAN1 TX 从 0x001 变为 0x101。
    yaw_motor->SetMode(yaw_mode);
    // 上电仍会执行原本的回中流程；先用与单电机例程一致的低速参数。
    yaw_motor->SetPosParams(0.5f);

    // 初始化云台对象
    gimbal_data.pitch_motor = pitch_motor;
    gimbal_data.yaw_motor = yaw_motor;
    gimbal_data.data = gimbal_init_data;
    gimbal = new control::Gimbal(gimbal_data);
    gimbal_param = gimbal->GetData();
}

inline bool gimbal_en() {
    bool gimbal_en = true;
    gimbal_en &= remote_mode != REMOTE_MODE_KILL;
#ifdef HAS_REFEREE
    gimbal_en &= referee->game_robot_status.mains_power_gimbal_output;
#endif
    return gimbal_en;
}

void check_kill() {
    while (!gimbal_en()) {
        // DM 的 Disable() 会真的发管理帧，只在状态变化时发，避免 1kHz 刷屏
        if (pitch_motor->IsEnable() || yaw_motor->IsEnable()) {
            yaw_motor->Disable();
            pitch_motor->Disable();
        }
        osDelay(1);
    }
    // DM 电机必须显式使能，但同样只在状态变化时发一次；
    // 使能后 DmMotorBase 的后台线程会自己重发控制帧/补发使能帧
    if (!pitch_motor->IsEnable()) {
        pitch_motor->Enable();
    }
    if (!yaw_motor->IsEnable()) {
        yaw_motor->Enable();
    }
}