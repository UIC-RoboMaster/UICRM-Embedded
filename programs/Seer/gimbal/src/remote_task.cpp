/*###########################################################
# Copyright (c) 2026-2027. BNU-HKBU UIC RoboMaster         #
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

#include "Automata.h"
#include "remote_task.h"

#include "gimbal_task.h"
#include "shoot_data.h"
#include "shoot_task.h"
#include "sbus.h"
#include "referee_task.h"
#include "utils.h"
#ifdef HAS_MINIPC
#include "minipc_task.h"
#endif

controller::I6x* sbus = nullptr;
bool turbo_shoot = false;

RobotState robot{};

bool read_sbus(controller::I6xState& state) {
    state = {};
    if (sbus == nullptr)
        return false;
    const bool usable = sbus->GetState(state) && sbus->IsOnline() && !state.failsafe && !state.frame_lost;
    return usable;
}

bool read_refereerc(controller::RefereeRcFrame& state) {
    state = {};
    if (refereerc == nullptr)
        return false;
    return refereerc->GetState(state) && refereerc->IsOnline() && state.mode == controller::RefereeRcMode::C;
}

void init_remote() {
    sbus = new controller::I6x(&huart3);
}

void UpdateRobotState() {
    static BoolEdgeDetector turbo_edge{false};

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
        .item<control::AutomataInputRaw>(bool{}) // 2：IMU 和三个云台电机就绪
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

    // VT13 每次按下 SHIFT 或暂停键切换一次模式，长按不会连续切换。
    // 有 MiniPC：跟随 → 小陀螺 → 导航 → 跟随；无 MiniPC：跟随 ↔ 小陀螺。
    // 这里只保存 VT13 的模式请求，i6X 有效时使用后面的 SwC 映射。
    auto change_mode = TRANLOGIC {
        return COMPONENT(0).upEdge() || COMPONENT(1).upEdge();
    };
    static auto mode_aut = control::AutomataBuilder<ChassisMode>()
        .item<control::AutomataInputEdge>(bool{}) // 0：SHIFT 键
        .item<control::AutomataInputEdge>(bool{}) // 1：暂停键
        .transition<ChassisMode::FOLLOW, ChassisMode::SPIN>(change_mode)
#ifdef HAS_MINIPC
        .transition<ChassisMode::SPIN, ChassisMode::AUTOPILOT>(change_mode)
        .transition<ChassisMode::AUTOPILOT, ChassisMode::FOLLOW>(change_mode)
#else
        .transition<ChassisMode::SPIN, ChassisMode::FOLLOW>(change_mode)
#endif
        .build<ChassisMode::FOLLOW>();

    // 摩擦轮这里只处理开关请求；加速等待和 READY 由 shoot_task 管理。
    // i6X 用 SwB 档位，VT13 用按下边沿直接切换状态，不另存开关标志。
    auto friction_on = TRANLOGIC {
        return COMPONENT(0).get() && (COMPONENT(1).get() ? COMPONENT(2).get() :
            COMPONENT(3).upEdge() || COMPONENT(4).upEdge());
    };
    auto friction_off = TRANLOGIC {
        const bool toggle = COMPONENT(3).upEdge() || COMPONENT(4).upEdge();
        // 刚从 i6X 回退到 VT13 时，须由 VT13 重新请求开启。
        return !COMPONENT(0).get() || (COMPONENT(1).get() ? !COMPONENT(2).get() :
            (COMPONENT(1).downEdge() ? !toggle : toggle));
    };
    static auto friction_request_aut = control::AutomataBuilder<bool>()
        .item<control::AutomataInputRaw>(bool{})  // 0：整车运行
        .item<control::AutomataInputEdge>(bool{}) // 1：i6X 有效，同时检测控制源切换
        .item<control::AutomataInputRaw>(bool{})  // 2：SwB 下档
        .item<control::AutomataInputEdge>(bool{}) // 3：VT13 的 Z 键
        .item<control::AutomataInputEdge>(bool{}) // 4：VT13 左侧按钮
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
        .item<control::AutomataInputEdge>(bool{}) // 0：SwA 下档或鼠标左键请求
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

    // 读取输入：i6X 有效时优先使用，否则回退到 VT13 的 C 模式。
    controller::I6xState rc{};
    controller::RefereeRcFrame vt13{};
    const bool sbus_online = read_sbus(rc);
    const bool use_vt13 = !sbus_online && read_refereerc(vt13);
#ifdef HAS_REFEREE
    const bool robot_dead = referee_protocol != nullptr && referee_protocol->IsDead();
    const bool referee_permit =
        referee_protocol != nullptr &&
        (referee_protocol->robot_status.shooter_barrel_heat_limit - referee_protocol->BarrelHeat17mm()) >= 100;
#else
    const bool robot_dead = false;
    const bool referee_permit = true;
#endif
    // 有可用遥控输入且机器人存活才允许使能；i6X 有效时还要求 SwD 在上档。
    // 因此 SwD 下档不会通过 VT13 回退绕过停用。
    const bool enabled = !robot_dead && (sbus_online ? rc.sw_d == controller::TwoPositionSwitch::Up : use_vt13);
    // 临时排查 INIT：注释云台电机在线检查，保留 IMU 就绪判断。
    const bool hardware_ready = dm_imu->EulerReady();
    //    && pitch_motor->IsOnline() && upper_yaw_motor->IsOnline() && lower_yaw_motor->IsOnline();

    // 无效 VT13 输入统一清零，后面直接使用，不重复拷贝和检查键鼠输入。
    if (!enabled || !hardware_ready || !use_vt13)
        vt13 = {};
    mode_aut.input(std::make_tuple(static_cast<bool>(vt13.keyboard.bit.SHIFT), vt13.pause));
    ChassisMode requested = mode_aut.state();
    // SwC：上档手动跟随，中档手动小陀螺，下档自动（导航 + 自瞄）。
    if (sbus_online) {
        switch (rc.sw_c) {
            case controller::ThreePositionSwitch::Up:
                requested = ChassisMode::FOLLOW;
                break;
            case controller::ThreePositionSwitch::Mid:
                requested = ChassisMode::SPIN;
                break;
            case controller::ThreePositionSwitch::Down:
                requested = ChassisMode::AUTOPILOT;
                break;
        }
    }
    // 未编译 MiniPC 支持时，选择导航会作为不支持的模式交给整车状态机处理。
    bool mode_supported = true;
#ifndef HAS_MINIPC
    mode_supported = requested != ChassisMode::AUTOPILOT;
#endif

    // 回中由云台任务每周期执行；这里只按进入 INIT 的时刻限时，到时才允许离开。
    static uint32_t init_started_ms = 0;
    // 只有已经处在 INIT 时才可能到时，进入 INIT 的那一周期必定为 false。
    const bool init_done = robot.mode == RobotMode::INIT && HAL_GetTick() - init_started_ms >= seer::kInitDurationMs;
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
            Buzzer_Sing(SingCaliDone);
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
            host::host_navigation_cmd_t autopilot{};
            host::host_aim_cmd_t autoaim{};
            if (read_autopilot(autopilot))
                robot.chassis = ChassisMode::AUTOPILOT;
            autoaim_permit = read_autoaim(autoaim) && (autoaim.shoot != 0);
        }
    }
#endif
    // VT13：F 切换热量许可绕过。
    turbo_edge.input(static_cast<bool>(vt13.keyboard.bit.F));
    if (!running)
        turbo_shoot = false;
    else if (turbo_edge.posEdge())
        turbo_shoot = !turbo_shoot;
    friction_request_aut.input(
        std::make_tuple(
            running,
            sbus_online,
            rc.sw_b == controller::TwoPositionSwitch::Down,
            static_cast<bool>(vt13.keyboard.bit.Z),
            running && vt13.left_button
        )
    );
    robot.friction_requested = friction_request_aut.state();

    // 开关请求撤销时立即停拨弹；加速是否完成读取 shoot_task 的 READY。
    // 整车模式切换当周期也禁止拨弹，并把请求置 false，重新计算持续按住的时间。
    bool shoot_permitted =
        autoaim_permit && steering_motor->IsOnline() && (referee_permit || SHOOT_REFEREE == 0 || turbo_shoot);
#ifdef HAS_REFEREE
    shoot_permitted = shoot_permitted && (referee_protocol != nullptr &&
                                          referee_protocol->robot_status.power_management_shooter_output != 0);
#endif
    // 非运行状态下开关请求必为 false，allowed 已据此禁止拨弹。
    // 保留模式切换时的请求复位，避免在 STOP/INIT 中长按被计入新模式的连发时间。
    shoot_aut.input(
        std::make_tuple(
            !mode_changed && (sbus_online ? rc.sw_a == controller::TwoPositionSwitch::Down : vt13.mouse.left),
            !mode_changed && vt13.trigger,
            shoot_permitted
        )
    );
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
