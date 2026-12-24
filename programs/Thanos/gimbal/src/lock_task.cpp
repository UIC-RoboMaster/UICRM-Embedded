#include "lock_task.h"

#include <cmath>

#include "main.h"
#include "public_port.h"
#include "remote_task.h"
#include "utils.h"

driver::Motor3508* lock_motor = nullptr;

enum LockState {
    WAIT_MID,
    IDLE,
    STARTING_PRIME,
    STARTING,
    HOLDING,
};

static LockState lock_state = WAIT_MID;
static uint32_t start_ms = 0;
static controller::ThreePositionSwitch last_switch = controller::ThreePositionSwitch::Mid;

static void stop_lock() {
    lock_motor->Disable();
    lock_motor->SetOutput(0);
    lock_state = WAIT_MID;
}

void init_lock() {
    lock_motor = new driver::Motor3508(can2, RX_ID);
    lock_motor->SetTransmissionRatio(RATIO);
    lock_motor->SetMode(driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA);
    lock_motor->SetTarget(0.0f);
    lock_motor->Disable();
}

void lock_register_callback() {
    driver::DjiMotorBase::RegisterPreOutputCallback([](void*) { lock_update(); }, nullptr);
}

void lock_update() {
    using enum controller::ThreePositionSwitch;

    controller::I6xState rc{};
    const bool online = read_sbus(rc);
    const auto sw = rc.channels[4] > 300 ? Up : (rc.channels[4] < -300 ? Down : Mid);
    const uint32_t now = HAL_GetTick();

    if (!online || !lock_motor->IsOnline()) {
        stop_lock();
        return;
    }
    if (lock_state == WAIT_MID) {
        if (sw == Mid)
            lock_state = IDLE;
        last_switch = sw;
        return;
    }

    if ((lock_state == STARTING_PRIME || lock_state == STARTING) && now - start_ms >= START_MS) {
        lock_state = HOLDING;
        lock_motor->ReInitPID(hold_theta_pid_init, driver::DjiMotorBase::THETA);
        lock_motor->ReInitPID(hold_omega_pid_init, driver::DjiMotorBase::OMEGA);
        lock_motor->SetOutput(clip<int16_t>(lock_motor->GetOutput(), -HOLD_RAW, HOLD_RAW));
    }

    if (lock_state == STARTING_PRIME) {
        lock_motor->ReInitPID(move_theta_pid_init, driver::DjiMotorBase::THETA);
        lock_motor->ReInitPID(move_omega_pid_init, driver::DjiMotorBase::OMEGA);
        lock_state = STARTING;
    }

    // 中位保留目标。动作期间拨动可改变方向，但不能延长本轮计时。
    if (sw != last_switch && sw != Mid) {
        const int endpoint = sw == Up ? OPEN_RAW : CLOSED_RAW;
        const float turn = 2.0f * PI;
        const float target =
            lock_motor->GetOutputShaftTheta() +
            std::remainder(endpoint * turn / driver::Motor3508Config::MAX_RAW_THETA - lock_motor->GetTheta(), turn) /
                RATIO;
        if ((lock_state != STARTING_PRIME && lock_state != STARTING) || target != lock_motor->GetTarget()) {
            if (lock_state != STARTING_PRIME && lock_state != STARTING)
                start_ms = now;
            lock_motor->SetTarget(target);
            lock_motor->ReInitPID(zero_pid_init, driver::DjiMotorBase::THETA);
            lock_motor->ReInitPID(zero_pid_init, driver::DjiMotorBase::OMEGA);
            lock_motor->SetOutput(0);
            lock_state = STARTING_PRIME;
            lock_motor->Enable();
        }
    }
    last_switch = sw;
}
