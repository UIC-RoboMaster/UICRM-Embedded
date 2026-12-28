/*###########################################################
 # Copyright (c) 2026-2027. BNBU/UIC RoboMaster             #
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

#include "remote_dt7_task.h"

#include "Automata.h"
#include "buzzer_songs.h"
#include "buzzer_task.h"
#include "gimbal_task.h"
#include "main.h"
#include "referee_task.h"
#include "user_define.h"
#include "utils.h"
#ifdef HAS_MINIPC
#include "minipc_task.h"
#endif

controller::DBUS* dt7 = nullptr;
bool turbo_shoot = false;

RobotState robot{};

namespace {
    int16_t lock_channel = 0;  // 映射给锁止任务的虚拟三档通道
    bool lock_open = false;    // 右拨杆上拨时在开/关之间切换
}  // namespace

bool read_dt7(controller::DbusFrame& state) {
    state = {};
    return dt7 != nullptr && dt7->IsOnline() && dt7->GetState(state);
}

bool read_sbus(controller::I6xState& state) {
    state = {};
    controller::DbusFrame frame{};
    if (!read_dt7(frame) || frame.right_switch == controller::ThreePositionSwitch::Down)
        return false;
    // 兼容现有控制任务：channels[2]/[3] 为云台 pitch/yaw，channels[4] 为右拨杆切换的锁止三档。
    state.channels[0] = frame.channels[0];
    state.channels[1] = frame.channels[1];
    state.channels[2] = frame.channels[3];
    state.channels[3] = frame.channels[2];
    state.channels[4] = lock_channel;
    state.sw_a = frame.left_switch == controller::ThreePositionSwitch::Down ? controller::TwoPositionSwitch::Down :
                                                                              controller::TwoPositionSwitch::Up;
    state.sw_b = robot.friction_requested ? controller::TwoPositionSwitch::Down : controller::TwoPositionSwitch::Up;
    switch (robot.chassis) {
        case ChassisMode::FOLLOW:
            state.sw_c = controller::ThreePositionSwitch::Up;
            break;
        case ChassisMode::SPIN:
            state.sw_c = controller::ThreePositionSwitch::Mid;
            break;
        case ChassisMode::AUTOPILOT:
            state.sw_c = controller::ThreePositionSwitch::Down;
            break;
        case ChassisMode::STOP:
            state.sw_c = controller::ThreePositionSwitch::Mid;
            break;
    }
    state.sw_d = frame.right_switch == controller::ThreePositionSwitch::Down ? controller::TwoPositionSwitch::Down :
                                                                               controller::TwoPositionSwitch::Up;
    return true;
}

bool read_refereerc(controller::RefereeRcFrame& state) {
    state = {};
    if (refereerc == nullptr)
        return false;
    return refereerc->GetState(state) && refereerc->IsOnline() && state.mode == controller::RefereeRcMode::C;
}

bool remote_online() {
    return dt7 != nullptr && dt7->IsOnline();
}

void init_remote() {
    dt7 = new controller::DBUS(&huart3);
}

void UpdateRobotState() {
    static BoolEdgeDetector turbo_edge{false};
    static BoolEdgeDetector lock_up_edge{false};

    // 状态转换定义：static 保留当前状态；后面的 input() 每周期驱动一次。
    // COMPONENT(n) 对应下面第 n 个 item，编号从 0 开始；input() 的参数顺序必须一致。
    // get() 读取当前输入，upEdge() 检测刚按下，ReverseTag 表示将条件取反。
    // 每次 input() 最多转换一次；同一出发状态下，先写的转换先判断，首次满足后停止判断。
    // clang-format off
    auto disabled = TRANLOGIC { return !COMPONENT(0).get(); };
    // 启动阶段等待云台初始化，只将不支持的模式视为故障。
    auto startup_fault = TRANLOGIC {
        return COMPONENT(0).get() && !COMPONENT(1).get();
    };
    // 运行中则要求硬件持续就绪，IMU 或云台电机异常也要进入故障。
    auto running_fault = TRANLOGIC {
        return !COMPONENT(1).get() || !COMPONENT(2).get();
    };
    auto auto_requested = TRANLOGIC { return COMPONENT(4).get(); };
    // 整车转换优先级：停用 > 故障 > 正常切换。没有满足的转换时保持当前状态。
    static auto robot_mode_aut = control::AutomataBuilder<RobotMode>()
        .item<control::AutomataInputRaw>(bool{}) // 0：整车使能
        .item<control::AutomataInputRaw>(bool{}) // 1：固件支持所请求的模式
        .item<control::AutomataInputRaw>(bool{}) // 2：云台电机就绪
        .item<control::AutomataInputRaw>(bool{}) // 3：云台已完成本次初始化
        .item<control::AutomataInputRaw>(bool{}) // 4：请求自动模式
        // 停用时保持 STOP；使能后检查模式，再进入 INIT。
        .transition<RobotMode::STOP, RobotMode::FAULT>(startup_fault)
        .transition<RobotMode::STOP, RobotMode::INIT>(disabled, control::ReverseTag{})
        // 初始化完成后按当前请求进入手动或自动，不需要额外经过手动状态。
        .transition<RobotMode::INIT, RobotMode::STOP>(disabled)
        .transition<RobotMode::INIT, RobotMode::FAULT>(startup_fault)
        .transition<RobotMode::INIT, RobotMode::AUTO>(TRANLOGIC {
            return COMPONENT(2).get() && COMPONENT(3).get() && COMPONENT(4).get();
        })
        .transition<RobotMode::INIT, RobotMode::MANUAL>(TRANLOGIC {
            return COMPONENT(2).get() && COMPONENT(3).get() && !COMPONENT(4).get();
        })
        // 手动与自动可以直接互相切换；停用和故障始终优先。
        .transition<RobotMode::MANUAL, RobotMode::STOP>(disabled)
        .transition<RobotMode::MANUAL, RobotMode::FAULT>(running_fault)
        .transition<RobotMode::MANUAL, RobotMode::AUTO>(auto_requested)
        .transition<RobotMode::AUTO, RobotMode::STOP>(disabled)
        .transition<RobotMode::AUTO, RobotMode::FAULT>(running_fault)
        .transition<RobotMode::AUTO, RobotMode::MANUAL>(auto_requested, control::ReverseTag{})
        // 故障恢复后必须重新初始化，不能直接恢复运动。
        .transition<RobotMode::FAULT, RobotMode::STOP>(disabled)
        .transition<RobotMode::FAULT, RobotMode::INIT>(running_fault, control::ReverseTag{})
        .build<RobotMode::STOP>();

    // DT7 右拨杆原为模式切换，现改作锁止控制；原有模式切换逻辑保留但暂不使用。
    auto change_mode = TRANLOGIC {
        return COMPONENT(0).upEdge() || COMPONENT(1).upEdge() || COMPONENT(2).upEdge();
    };
    static auto mode_aut = control::AutomataBuilder<ChassisMode>()
        .item<control::AutomataInputEdge>(bool{}) // 0：DT7 右拨杆上档
        .item<control::AutomataInputEdge>(bool{}) // 1：SHIFT 键
        .item<control::AutomataInputEdge>(bool{}) // 2：暂停键
        .transition<ChassisMode::FOLLOW, ChassisMode::SPIN>(change_mode)
#ifdef HAS_MINIPC
        .transition<ChassisMode::SPIN, ChassisMode::AUTOPILOT>(change_mode)
        .transition<ChassisMode::AUTOPILOT, ChassisMode::FOLLOW>(change_mode)
#else
        .transition<ChassisMode::SPIN, ChassisMode::FOLLOW>(change_mode)
#endif
        .build<ChassisMode::FOLLOW>();

    // 摩擦轮只处理开关请求；DT7 左拨杆上档边沿、Z 键或左侧按钮切换一次。
    auto friction_on = TRANLOGIC {
        const bool toggle = COMPONENT(0).upEdge() || COMPONENT(1).upEdge() || COMPONENT(2).upEdge();
        return COMPONENT(3).get() && toggle;
    };
    auto friction_off = TRANLOGIC {
        const bool toggle = COMPONENT(0).upEdge() || COMPONENT(1).upEdge() || COMPONENT(2).upEdge();
        return !COMPONENT(3).get() || toggle;
    };
    static auto friction_request_aut = control::AutomataBuilder<bool>()
        .item<control::AutomataInputEdge>(bool{}) // 0：DT7 左拨杆上档
        .item<control::AutomataInputEdge>(bool{}) // 1：VT13 的 Z 键
        .item<control::AutomataInputEdge>(bool{}) // 2：VT13 左侧按钮
        .item<control::AutomataInputRaw>(bool{})  // 3：整车运行
        .transition<true, false>(friction_off)
        .transition<false, true>(friction_on)
        .build<false>();

    // 拨弹：有请求且允许发射时进入单发，持续请求超过 300 个遥控周期后进入连发。
    // 请求撤销或任一发射许可失效，优先回到 STOP。
    auto allowed = TRANLOGIC {
        return (COMPONENT(0).get() || COMPONENT(1).get()) &&
            robot.friction_requested && robot.friction == FrictionMode::READY && COMPONENT(2).get();
    };
    static auto shoot_aut = control::AutomataBuilder<ShootMode>()
        .item<control::AutomataInputEdge>(bool{}) // 0：DT7 左拨杆下档/鼠标左键或 VT13 鼠标左键
        .item<control::AutomataInputEdge>(bool{}) // 1：VT13 扳机请求
        .item<control::AutomataInputRaw>(bool{})  // 2：综合发射许可
        .transition<ShootMode::SINGLE, ShootMode::STOP>(allowed, control::ReverseTag{})
        .transition<ShootMode::BURST, ShootMode::STOP>(allowed, control::ReverseTag{})
        .transition<ShootMode::STOP, ShootMode::SINGLE>(allowed)
        .transition<ShootMode::SINGLE, ShootMode::BURST>(TRANLOGIC {
            return (COMPONENT(0).get() && COMPONENT(0).lastUpdate() > 300) ||
                   (COMPONENT(1).get() && COMPONENT(1).lastUpdate() > 300);
        })
        .build<ShootMode::STOP>();
    // clang-format on

    // 读取输入：DT7 有效时优先使用，否则回退到 VT13 的 C 模式。
    controller::DbusFrame frame{};
    controller::RefereeRcFrame vt13{};
    const bool dt7_online = read_dt7(frame);
    const bool use_vt13 = !dt7_online && read_refereerc(vt13);
#ifdef HAS_REFEREE
    const bool robot_dead = referee->game_robot_status.remain_HP == 0;
    const bool referee_permit =
        (referee->game_robot_status.shooter_heat_limit - referee->power_heat_data.shooter_id1_17mm_cooling_heat) >= 100;
#else
    const bool robot_dead = false;
    const bool referee_permit = true;
#endif
    // 右拨杆上拨切换锁止（开/关交替），下档急停。
    const bool lock_up = dt7_online && frame.right_switch == controller::ThreePositionSwitch::Up;
    lock_up_edge.input(lock_up);
    if (lock_up_edge.posEdge())
        lock_open = !lock_open;
    lock_channel = lock_up ? (lock_open ? 660 : -660) : 0;
    // 有可用遥控输入且机器人存活才允许使能；DT7 有效时右拨杆下档为急停。
    const bool enabled =
        !robot_dead && (dt7_online ? frame.right_switch != controller::ThreePositionSwitch::Down : use_vt13);
    // Thanos 暂无 IMU 任务，云台电机在线即视为硬件就绪。
    const bool hardware_ready = pitch_motor->IsOnline() && yaw_motor->IsOnline();

    // 无效 VT13 输入统一清零，后面直接使用，不重复拷贝和检查键鼠输入。
    if (!enabled || !hardware_ready || !use_vt13)
        vt13 = {};

    // 原有模式切换逻辑保留但暂不使用；后续恢复时把右拨杆等输入接回即可。
    mode_aut.input(std::make_tuple(false, false, false));
    ChassisMode requested = mode_aut.state();
    // 未编译 MiniPC 支持时，选择导航会作为不支持的模式交给整车状态机处理。
    bool mode_supported = true;
#ifndef HAS_MINIPC
    mode_supported = requested != ChassisMode::AUTOPILOT;
#endif

    // 回中由云台任务每周期执行；这里只按进入 INIT 的时刻限时，到时才允许离开。
    static uint32_t init_started_ms = 0;
    // 只有已经处在 INIT 时才可能到时，进入 INIT 的那一周期必定为 false。
    const bool init_done = robot.mode == RobotMode::INIT && HAL_GetTick() - init_started_ms >= thanos::kInitDurationMs;
    robot_mode_aut.input(
        std::make_tuple(enabled, mode_supported, hardware_ready, init_done, requested == ChassisMode::AUTOPILOT)
    );
    const bool mode_changed = robot.mode != robot_mode_aut.state();
    if (mode_changed) {
        const RobotMode next_mode = robot_mode_aut.state();
        // 每次重新进入 INIT 都从头计时，不沿用上一轮的完成结果。
        if (next_mode == RobotMode::INIT)
            init_started_ms = HAL_GetTick();
        // 初始化结束并进入可操作模式时提示一次。
        if (robot.mode == RobotMode::INIT && (next_mode == RobotMode::MANUAL || next_mode == RobotMode::AUTO))
            Buzzer_Sing(driver::songs::SingCaliDone);
    }
    robot.mode = robot_mode_aut.state();

    const bool running = robot_running(robot);
    robot.chassis = robot.mode == RobotMode::MANUAL ? requested : ChassisMode::STOP;
    bool autoaim_permit = robot.mode != RobotMode::AUTO;
#ifdef HAS_MINIPC
    if (minipc != nullptr) {
        // 切换模式后等新指令；仅 AUTO 消费导航和自瞄结果。
        if (mode_changed)
            minipc->InvalidateControl();
        if (robot.mode == RobotMode::AUTO) {
            communication::robot_move_t autopilot{};
            communication::target_angle_t autoaim{};
            if (minipc->ReadAutopilot(autopilot))
                robot.chassis = ChassisMode::AUTOPILOT;
            autoaim_permit = minipc->ReadAutoAim(autoaim) && autoaim.shoot_cmd;
        }
    }
#endif
    // F 切换热量许可绕过。
    const bool turbo_key =
        enabled && (dt7_online ? static_cast<bool>(frame.keyboard.bit.F) : static_cast<bool>(vt13.keyboard.bit.F));
    turbo_edge.input(turbo_key);
    if (!running)
        turbo_shoot = false;
    else if (turbo_edge.posEdge())
        turbo_shoot = !turbo_shoot;
    const bool dt7_left_up = dt7_online && frame.left_switch == controller::ThreePositionSwitch::Up;
    friction_request_aut.input(std::make_tuple(
        running && dt7_left_up,
        static_cast<bool>(vt13.keyboard.bit.Z),
        running && vt13.left_button,
        running
    ));
    robot.friction_requested = friction_request_aut.state();

    // 开关请求撤销时立即停拨弹；加速是否完成读取 shoot_task 的 READY。
    // 整车模式切换当周期也禁止拨弹，并把请求置 false，重新计算持续按住的时间。
    bool shoot_permitted = autoaim_permit && (referee_permit || SHOOT_REFEREE == 0 || turbo_shoot);
#ifdef HAS_REFEREE
    shoot_permitted = shoot_permitted && referee->game_robot_status.mains_power_shooter_output;
#endif
    // 非运行状态下开关请求必为 false，allowed 已据此禁止拨弹。
    // 保留模式切换时的请求复位，避免在 STOP/INIT 中长按被计入新模式的连发时间。
    const bool dt7_shoot =
        dt7_online && (frame.left_switch == controller::ThreePositionSwitch::Down || frame.mouse.left);
    shoot_aut.input(std::make_tuple(
        !mode_changed && (dt7_online ? dt7_shoot : static_cast<bool>(vt13.mouse.left)),
        !mode_changed && vt13.trigger,
        shoot_permitted
    ));
    // 只在进入 SINGLE 时增加序号，发射任务据此执行一次请求。
    if (shoot_aut.state() == ShootMode::SINGLE && robot.shoot != ShootMode::SINGLE)
        ++robot.single_shot_sequence;
    robot.shoot = shoot_aut.state();

    // 整车模式切换序号用于让其他任务识别切换，重置各自的控制目标或内部状态。
    if (mode_changed)
        ++robot.control_epoch;
}

osThreadId_t remoteTaskHandle;
void remoteTask(void* arg) {
    UNUSED(arg);
    osDelay(1000);
    while (true) {
        UpdateRobotState();
        osDelay(REMOTE_OS_DELAY);
    }
}
