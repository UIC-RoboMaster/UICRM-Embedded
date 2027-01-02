/*###########################################################
 # Copyright (c) 2023-2024. BNU-HKBU UIC RoboMaster         #
 ###########################################################*/

#include "lift_task.h"
#include "cmath"
#include "main.h"
#include "bsp_print.h"
#include "can_bridge.h"

namespace {
    volatile float lift_position_command = 0.0f;
    volatile bool lift_enable_command = false;
    constexpr float kMaxPosition = 0.0f;    // 最大行程，待测
    constexpr float kClimbPosition = 0.0f;  // 上台高度，待测
    constexpr float kTolerance = 0.01f;    // 到位误差初值

}

enum class LiftState {
    Hold,
    Move,
    Stop
};

osThreadId_t liftTaskHandle = nullptr;

void update_lift_command(
    communication::can_bridge_ext_id_t ext_id, communication::can_bridge_data_t data, void* args
) {
    UNUSED(args);
    if (ext_id.data.tx_id != 0x51 || ext_id.data.type != communication::CAN_BRIDGE_TYPE_TWO_FLOAT)
        return;

    lift_position_command = data.data_two_float.data[0];
    lift_enable_command = data.data_two_float.data[1] > 0.5f;

}

void move(float target_position) {
    LeftLift_motor->SetTarget(target_position);
    RightLift_motor->SetTarget(target_position);

    LeftLift_motor->Enable();
    RightLift_motor->Enable();
}

void hold(float target_position) {
    move(target_position);
}

void liftTask(void* arg) {
    UNUSED(arg);
    LiftState situation = LiftState::Stop;
    uint32_t last_print = HAL_GetTick() - 100;
    float target_position = 0.0f;
    while (true) {
        const bool left_online = LeftLift_motor->IsOnline();
        const bool right_online = RightLift_motor->IsOnline();
        const bool motor_online = left_online && right_online;

        const float left_position = LeftLift_motor->GetOutputShaftTheta();

        const float right_position = RightLift_motor->GetOutputShaftTheta();

        target_position = lift_position_command * kMaxPosition;
        const float left_error = target_position - (-left_position);
        const float right_error = target_position - right_position;

        if (!motor_online || !lift_enable_command) {
            situation = LiftState::Stop;
        }
        else if (fabsf(left_error) < kTolerance &&
                 fabsf(right_error) < kTolerance) {
            situation = LiftState::Hold;
                 }
        else {
            situation = LiftState::Move;
        }

        switch (situation) {
        case LiftState::Hold: {
            hold(target_position);
            break;
        }
        case LiftState::Move: {
            move(target_position);
            break;
        }
        case LiftState::Stop: {
            LeftLift_motor->Disable();
            RightLift_motor->Disable();
            break;
        }
        }
        const uint32_t now = HAL_GetTick();
        if (now - last_print >= 100) {
            last_print = now;
            print("[LIFT] on=%d/%d L6_rad=%.5f R5_rad=%.5f enabled=%d/%d\r\n",
                  left_online, right_online, left_position, right_position,
                  LeftLift_motor->IsEnable(), RightLift_motor->IsEnable());
        }

        osDelay(10);
    }
}
