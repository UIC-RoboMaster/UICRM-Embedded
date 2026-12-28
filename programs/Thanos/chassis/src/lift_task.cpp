/*###########################################################
 # Copyright (c) 2023-2024. BNU-HKBU UIC RoboMaster         #
 ###########################################################*/

#include "lift_task.h"

#include "main.h"

namespace {
    volatile float lift_speed_command = 0.0f;
    volatile bool lift_enable_command = false;
    volatile uint32_t lift_command_received_ms = 0;
}

osThreadId_t liftTaskHandle = nullptr;

void update_lift_command(
    communication::can_bridge_ext_id_t ext_id, communication::can_bridge_data_t data, void* args
) {
    UNUSED(args);
    if (ext_id.data.tx_id != 0x51 || ext_id.data.type != communication::CAN_BRIDGE_TYPE_TWO_FLOAT)
        return;

    lift_speed_command = data.data_two_float.data[0];
    lift_enable_command = data.data_two_float.data[1] > 0.5f;
    lift_command_received_ms = HAL_GetTick();
}

void liftTask(void* arg) {
    UNUSED(arg);

    bool lift_active = false;
    bool lift_was_moving = false;

    while (true) {
        const bool command_fresh = HAL_GetTick() - lift_command_received_ms <= 100;
        const bool lift_enabled = command_fresh && lift_enable_command && LeftLift_motor->IsOnline() &&
                                  RightLift_motor->IsOnline();
        const float lift_speed = lift_enabled ? lift_speed_command : 0.0f;
        const bool lift_moving = lift_speed != 0.0f;

        if (lift_enabled) {
            if (!lift_active || lift_moving != lift_was_moving) {
                LeftLift_motor->Disable();
                RightLift_motor->Disable();

                const uint8_t lift_mode = lift_moving ? driver::DjiMotorBase::OMEGA
                                                      : (driver::DjiMotorBase::THETA |
                                                         driver::DjiMotorBase::OMEGA);
                LeftLift_motor->SetMode(lift_mode | driver::DjiMotorBase::INVERTED);
                RightLift_motor->SetMode(lift_mode);

                if (!lift_moving) {
                    LeftLift_motor->SetTarget(-LeftLift_motor->GetOutputShaftTheta());
                    RightLift_motor->SetTarget(RightLift_motor->GetOutputShaftTheta());
                }
            }

            if (lift_moving) {
                LeftLift_motor->SetTarget(lift_speed);
                RightLift_motor->SetTarget(lift_speed);
            }

            lift_active = true;
            lift_was_moving = lift_moving;
        } else {
            lift_active = false;
            lift_was_moving = false;
        }

        if (lift_active) {
            LeftLift_motor->Enable();
            RightLift_motor->Enable();
        } else {
            LeftLift_motor->Disable();
            RightLift_motor->Disable();
        }

        osDelay(10);
    }
}

