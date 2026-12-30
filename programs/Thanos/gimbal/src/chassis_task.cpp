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

#include "chassis_task.h"
osThreadId_t chassisTaskHandle;

const float chassis_max_xy_speed = 2 * PI * 10;
const float chassis_max_t_speed = 2 * PI * 5;
static const int16_t vt13_rocker_deadband = 20;

float chassis_vx = 0;
float chassis_vy = 0;
float chassis_vt = 0;
bool chassis_boost_flag = true;

control::ChassisCanBridgeSender* chassis = nullptr;

void chassisTask(void* arg) {
    UNUSED(arg);
    kill_chassis();
    osDelay(1000);

    while (true) {
        controller::I6xState rc{};
        controller::RefereeRcFrame refereerc_state{};
        const bool use_i6x = read_sbus(rc);
        const auto mode = robot.chassis;
        if (robot.mode != RobotMode::MANUAL || (mode != ChassisMode::FOLLOW && mode != ChassisMode::SPIN) ||
            !yaw_motor->IsOnline() ||
            !(use_i6x ? rc.sw_d == controller::TwoPositionSwitch::Up : read_refereerc(refereerc_state))) {
            kill_chassis();
            osDelay(CHASSIS_OS_DELAY);
            continue;
        }
        chassis->Enable();

        // i6X 右杆控制平移，CH5 和 CH6 留给锁止和升降。
        float car_vx = 0;
        float car_vy = 0;
        float car_vt = 0;
        const float speed_scale = 0.5f / 660.0f;
        if (use_i6x) {
            car_vx = rc.channels[0] * speed_scale;
            car_vy = rc.channels[1] * speed_scale;
        } else if (abs(refereerc_state.channels[0]) > vt13_rocker_deadband ||
                   abs(refereerc_state.channels[1]) > vt13_rocker_deadband ||
                   abs(refereerc_state.channels[4]) > vt13_rocker_deadband) {
            car_vx = refereerc_state.channels[0] * speed_scale;
            car_vy = refereerc_state.channels[1] * speed_scale;
            car_vt = refereerc_state.channels[4] * speed_scale;
        } else {
            const auto& keyboard = refereerc_state.keyboard;
            const float keyboard_speed = keyboard.bit.SHIFT ? 1.0f : 0.5f;
            car_vx = (keyboard.bit.D - keyboard.bit.A) * keyboard_speed;
            car_vy = (keyboard.bit.W - keyboard.bit.S) * keyboard_speed;
            car_vt = keyboard.bit.E - keyboard.bit.Q;
        }

        // Thanos 未启用 IMU，直接使用 Yaw 编码器测得的底盘相对角。
        const float chassis_target_diff = wrapc<float>(-gimbal->getYawByMotor(), -PI, PI);

        // 底盘以底盘自己为基准的运动速度
        float sin_yaw = arm_sin_f32(chassis_target_diff);
        float cos_yaw = arm_cos_f32(chassis_target_diff);
        chassis_vx = cos_yaw * car_vx + sin_yaw * car_vy;
        chassis_vy = -sin_yaw * car_vx + cos_yaw * car_vy;
        chassis_vt = 0;

        if (mode == ChassisMode::FOLLOW) {
            // 读取底盘和云台yaw轴角度差，控制底盘转向云台的方向
            const float angle_threshold = 0.02f;
            float chassis_vt_pid_error = chassis_target_diff;
            if (fabs(chassis_vt_pid_error) < angle_threshold) {
                chassis_vt_pid_error = 0;
            }

            static control::ConstrainedPID* chassis_vt_pid = new control::ConstrainedPID(2 / (2 * PI), 0, 0, 0.5, 1);
            float vt = chassis_vt_pid->ComputeOutput(chassis_vt_pid_error);
            if (chassis_vt_pid_error != 0)
                chassis_vt = vt;
        }

        if (mode == ChassisMode::SPIN) {
            // 小陀螺模式，拨盘用来控制底盘加速度
            static float spin_speed = 1;
            spin_speed = spin_speed + car_vt * 0.01;
            spin_speed = clip<float>(spin_speed, -1, 1);
            chassis_vt = spin_speed;
        }

        // 进行缩放
        chassis_vx *= chassis_max_xy_speed;
        chassis_vy *= chassis_max_xy_speed;
        chassis_vt *= chassis_max_t_speed;

        static const float move_ease_ratio = 0.9;
        static const float turn_ease_ratio = 0.9;
        static Ease chassis_ease_vx(0, move_ease_ratio);
        static Ease chassis_ease_vy(0, move_ease_ratio);
        static Ease chassis_ease_vt(0, turn_ease_ratio);
        chassis_vx = chassis_ease_vx.Calc(chassis_vx);
        chassis_vy = chassis_ease_vy.Calc(chassis_vy);
        chassis_vt = chassis_ease_vt.Calc(chassis_vt);

        chassis->SetSpeed(chassis_vx, chassis_vy, chassis_vt);
        osDelay(1);

#ifdef HAS_REFEREE
        uint8_t buffer_percent = referee->power_heat_data.chassis_power_buffer * 100 / 60;
        uint8_t max_watt = referee->game_robot_status.chassis_power_limit;
#else
        uint8_t buffer_percent = 50;
        uint8_t max_watt = 100;
#endif
        // 如果传输的电压为0，底盘不会保存这个值，随后底盘的chassis_task会采样自己的电压值并更新。
        chassis->UpdatePower(true, max_watt, 0, buffer_percent);
        osDelay(CHASSIS_OS_DELAY);
    }
}

void init_chassis() {
    // 添加can bridge，注册本机ID
    if (can_bridge == nullptr)
        can_bridge = new communication::CanBridge(can1, 0x51);
    // 添加can bridge的底盘控制器
    chassis = new control::ChassisCanBridgeSender(can_bridge, 0x52);
    // 设置底盘各目标的寄存器id
    chassis->SetChassisRegId(0x70, 0x71, 0x72, 0x73);
    chassis->Disable();
}
void kill_chassis() {
    chassis->Disable();
}
