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

#include "chassis_can_bridge.h"
#include "canBridge_link.h"
#include "imu_task.h"
#ifdef HAS_MINIPC
#include "minipc_task.h"
#endif
osThreadId_t chassisTaskHandle;

const float chassis_max_xy_speed = 2 * PI * 10;
const float chassis_max_t_speed = 2 * PI * 5;

float chassis_vx = 0;
float chassis_vy = 0;
float chassis_vt = 0;

bool chassis_boost_flag = true;

namespace {
    communication::chassis_can_bridge* chassis_can_bridge = nullptr;

    // 0x80 TX：云台心跳。0~3：uint32 序号；4~7：uint32 开机时间 [ms]。
    // 序号由组件自动递增；停用底盘时仍按周期发送。
    void send_gimbal_heartbeat(uint32_t now) {
        static bool heartbeat_sent = false;
        static uint32_t last_heartbeat_ms = 0;
        if (!heartbeat_sent || now - last_heartbeat_ms >= chassis_link::heartbeat::send_period_ms) {
            chassis_can_bridge->SendHeartbeat(true, now);
            last_heartbeat_ms = now;
            heartbeat_sent = true;
        }
    }

    // 0x81 RX：底盘心跳。读取在线状态、序号和底盘开机时间。
    // 心跳只用于链路诊断，不替代 0x83 实测反馈的有效性检查。
    void receive_chassis_heartbeat(ChassisLinkStatus& status) {
        status.heartbeat_online =
            chassis_can_bridge->ReadHeartbeat(false, status.heartbeat_sequence, status.chassis_uptime_ms);
    }

    // 0x82 TX：0~5 为 float16 x/y/turn；6 的 bit0/1 为底盘/系统使能；7 保留。
    // command 是等效轮速控制量，不是反馈的 m/s、rad/s。
    void send_chassis_command(const control::chassis_speed& command, bool chassis_enabled, bool system_enabled) {
        if (chassis_can_bridge != nullptr) {
            chassis_can_bridge->SendCommand(command, chassis_enabled, system_enabled);
        }
    }

    // 0x83 RX：0~5 为 float16 vx/vy/vt；6 为电机在线掩码；7 为状态标志。
    // 电机 bit0~3：FL/FR/BL/BR；状态 bit0~3：使能/IMU 已校准/错误/功率限制开启。
    // 这里保留原始状态；是否可用于控制，由 get_chassis_feedback() 判断。
    void receive_chassis_feedback(ChassisLinkStatus& status) {
        status.feedback_fresh =
            chassis_can_bridge->ReadFeedback(status.feedback, status.motors_online, status.status_flags);
    }

    // 云台使用运动反馈的条件：帧未过期、IMU 已校准、无错误、所需电机全部在线。
    // 协议暂不支持 XY/yaw 分量级有效性，任一路无效时底盘整帧标记为错误。
    bool feedback_is_usable(const ChassisLinkStatus& status) {
        namespace status_bit = communication::chassis_status;
        namespace motor_bit = communication::chassis_motor;

        // Seer 使用反馈做前馈时，要求四个轮子全部在线。
        constexpr uint8_t required_motors =
            motor_bit::front_left | motor_bit::front_right | motor_bit::back_left | motor_bit::back_right;

        return status.feedback_fresh && (status.status_flags & status_bit::error) == 0 &&
               (status.status_flags & status_bit::imu_calibrated) != 0 &&
               (status.motors_online & required_motors) == required_motors;
    }

    // 0x84 TX：0 功率限制开关；1 功率上限 [W]；2 缓冲百分比；3 保留；4~7 float32 电压 [V]。
    // enabled 控制功率限制；voltage 为 0 时使用底盘本地电压。
    void send_chassis_power() {
        control::chassis_power power{};
        power.enabled = true;
#ifdef HAS_REFEREE
        if (referee_protocol != nullptr) {
            power.buffer_percent =
                static_cast<uint8_t>(clip<float>(referee_protocol->BufferEnergy() * 100.0f / 60.0f, 0.0f, 100.0f));
            // buffer 倍率最高为 1，模型预算限制在 90 W，给 100 W 留余量。
            power.max_watt = clip<float>(referee_protocol->robot_status.chassis_power_limit, 0.0f, 90.0f);
        } else {
            power.buffer_percent = 50;
            power.max_watt = 90;
        }
#else
        power.buffer_percent = 50;
        power.max_watt = 90;
#endif
        // Zero voltage requests the chassis board's local voltage sample.
        power.voltage = 0;
        chassis_can_bridge->SendPower(power);
    }

}  // namespace

void chassisTask(void* arg) {
    UNUSED(arg);
    uint32_t previous_epoch = 0;
    ChassisMode previous_chassis = ChassisMode::STOP;
    float keyboard_spin_speed_state = 1;
    Ease chassis_ease_vx(0, 1.0f);
    Ease chassis_ease_vy(0, 1.0f);
    Ease chassis_ease_vt(0, 0.9f);

    while (true) {
        send_gimbal_heartbeat(HAL_GetTick());  // 0x80 TX
        const RobotState state = robot;
        if (state.control_epoch != previous_epoch || state.chassis != previous_chassis) {
            chassis_ease_vx = Ease(0, 1.0f);
            chassis_ease_vy = Ease(0, 1.0f);
            chassis_ease_vt = Ease(0, 0.9f);
            keyboard_spin_speed_state = 1;
            previous_epoch = state.control_epoch;
            previous_chassis = state.chassis;
        }
        if (!robot_running(state) || state.chassis == ChassisMode::STOP || !dm_imu->EulerReady()) {
            kill_chassis();
            osDelay(1);
            send_chassis_power();  // 0x84 TX，停用时继续提供功率参数
            osDelay(CHASSIS_OS_DELAY);
            continue;
        }

#ifdef HAS_MINIPC
        if (state.chassis == ChassisMode::AUTOPILOT) {
            host::host_navigation_cmd_t autopilot{};
            if (!read_autopilot(autopilot)) {
                kill_chassis();
                chassis_ease_vx = Ease(0, 1.0f);
                chassis_ease_vy = Ease(0, 1.0f);
                chassis_ease_vt = Ease(0, 0.9f);
                send_chassis_power();
                osDelay(CHASSIS_OS_DELAY);
                continue;
            }
            // 导航输入使用车体坐标：x 向前、y 向右（发送端已取反/对齐）。
            // 底盘内部 x 向右、y 向前，只交换轴，不再按 IMU 或云台 yaw 旋转。
            chassis_vx = autopilot.vy;
            chassis_vy = autopilot.vx;
            // 导航给定非零转速即可边自转边平移；不叠加手动小陀螺转速。
            chassis_vt = autopilot.wz;
        } else
#endif
        {
            controller::I6xState rc{};
            controller::RefereeRcFrame vt13{};
            const bool sbus_online = read_sbus(rc);
            controller::KeyboardState keyboard{};
            if (!sbus_online && read_refereerc(vt13)) {
                keyboard = vt13.keyboard;
            }

            // 手动平移以枪口为基准，输入范围为 [-1, 1]。
            float target_vx, target_vy, target_vt;
            if (sbus_online) {
                target_vx = rc.channels[0] / 660.0f;
                target_vy = rc.channels[1] / 660.0f;
                // VrA 只选择方向；VrB 全行程直接映射为 0～1 的速度大小。
                const float spin_direction = rc.channels[4] > 0 ? 1.0f : (rc.channels[4] < 0 ? -1.0f : 0.0f);
                const float spin_magnitude = clip<float>((rc.channels[5] + 660.0f) / 1320.0f, 0.0f, 1.0f);
                target_vt = spin_direction * spin_magnitude;
            } else {
                // 使用键盘
                const float keyboard_speed = keyboard.bit.SHIFT ? 1 : 0.5;
                const float keyboard_spin_speed = 1;
                target_vx = (keyboard.bit.D - keyboard.bit.A) * keyboard_speed;
                target_vy = (keyboard.bit.W - keyboard.bit.S) * keyboard_speed;
                target_vt = (keyboard.bit.E - keyboard.bit.Q) * keyboard_spin_speed;
            }

            // 仅手动平移按枪口实际朝向转换到底盘坐标系。
            const float relative_yaw =
                wrapc<float>(gimbal->getUpperYawByMotor() + gimbal->getLowerYawByMotor(), -PI, PI);
            const float sin_yaw = arm_sin_f32(relative_yaw);
            const float cos_yaw = arm_cos_f32(relative_yaw);

            // relative_yaw 逆时针为正，x 向右、y 向前。
            // 枪口左转 90° 时，向前输入应转换为底盘向左。
            // Ares/Hero 的旧公式先对相对角取负，此处直接使用正角对应的矩阵。
            chassis_vx = cos_yaw * target_vx - sin_yaw * target_vy;
            chassis_vy = sin_yaw * target_vx + cos_yaw * target_vy;
            chassis_vt = 0;

            if (state.chassis == ChassisMode::FOLLOW) {
                // 底盘实时跟随小 yaw 输出端（枪口）的实际朝向。
                // 小 yaw 关节角相对大 yaw，需叠加大 yaw 关节角才是相对底盘的朝向。
                const float angle_threshold = 0.02f;
                float chassis_vt_pid_error = relative_yaw;
                if (fabs(chassis_vt_pid_error) < angle_threshold) {
                    chassis_vt_pid_error = 0;
                }

                static control::ConstrainedPID* chassis_vt_pid =
                    new control::ConstrainedPID(4 / (2 * PI), 0, 0, 0.5, 1);
                // 底盘转速正方向与统一 yaw 朝向相反（参照 Ares）。
                // 正的枪口相对角需要负的转速指令，底盘才能向枪口朝向靠拢。
                float vt = -chassis_vt_pid->ComputeOutput(chassis_vt_pid_error);
                if (chassis_vt_pid_error != 0)
                    chassis_vt = vt;
            }

            if (state.chassis == ChassisMode::SPIN) {
                if (sbus_online) {
                    // 遥控器直接给定有符号转速，切入时不经过固定正向初值。
                    chassis_vt = target_vt;
                } else {
                    // 键盘沿用 E/Q 调整转速的累加方式。
                    keyboard_spin_speed_state = clip<float>(keyboard_spin_speed_state + target_vt * 0.01, -1, 1);
                    chassis_vt = keyboard_spin_speed_state;
                }
            }
        }

        // 进行缩放
        chassis_vx *= chassis_max_xy_speed;
        chassis_vy *= chassis_max_xy_speed;
        chassis_vt *= chassis_max_t_speed;

        chassis_vx = chassis_ease_vx.Calc(chassis_vx);
        chassis_vy = chassis_ease_vy.Calc(chassis_vy);
        chassis_vt = chassis_ease_vt.Calc(chassis_vt);

        control::chassis_speed command{};
        command.x = chassis_vx;
        command.y = chassis_vy;
        command.turn = chassis_vt;
        send_chassis_command(command, true, true);  // 0x82 TX
        osDelay(1);
        send_chassis_power();  // 0x84 TX
        osDelay(CHASSIS_OS_DELAY);
    }
}

void init_chassis() {
    // 协议组件内部创建 CanBridge，并注册本机地址和接收回调。
    communication::chassis_can_bridge_config config;
    config.local_address = chassis_link::address::gimbal;
    config.peer_address = chassis_link::address::chassis;
    config.feedback_timeout_ms = chassis_link::feedback::timeout_ms;
    chassis_can_bridge = new communication::chassis_can_bridge(can1, config);
    kill_chassis();
}
void kill_chassis() {
    chassis_vx = 0;
    chassis_vy = 0;
    chassis_vt = 0;
    send_chassis_command({}, false, false);  // 0x82 TX：零目标、关闭两个使能标志
}

bool get_chassis_feedback(control::chassis_state& state) {
    state = {};
    if (chassis_can_bridge == nullptr)
        return false;

    // 直接读取组件的最新缓存，避免另加任务级缓存延迟云台前馈。
    ChassisLinkStatus status{};
    receive_chassis_feedback(status);  // 0x83 RX
    if (!feedback_is_usable(status)) {
        return false;
    }
    state = status.feedback;
    return true;
}

ChassisLinkStatus get_chassis_link_status() {
    ChassisLinkStatus status{};
    status.initialized = chassis_can_bridge != nullptr;
    if (!status.initialized)
        return status;

    // 字节解包在 CAN 回调内完成；此接口按需读取完整诊断信息，保留故障标志。
    receive_chassis_heartbeat(status);  // 0x81 RX
    receive_chassis_feedback(status);   // 0x83 RX
    return status;
}
