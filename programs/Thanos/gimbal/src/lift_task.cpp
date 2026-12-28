/*###########################################################
 # Copyright (c) 2023-2024. BNU-HKBU UIC RoboMaster         #
 ###########################################################*/

#include "lift_task.h"

#include "can_bridge.h"
#include "public_port.h"
#include "remote_task.h"

namespace {
    constexpr uint8_t kChassisCanBridgeId = 0x52;
    constexpr uint8_t kLiftRegisterId = 0x74;
    constexpr float kLiftSpeed = 1.0f;

    void send_lift_command(float speed, bool enable) {
        communication::can_bridge_ext_id_t id{};
        id.data.rx_id = kChassisCanBridgeId;
        id.data.reg = kLiftRegisterId;
        id.data.type = communication::CAN_BRIDGE_TYPE_TWO_FLOAT;

        communication::can_bridge_data_t data{};
        data.data_two_float.data[0] = enable ? speed : 0.0f;
        data.data_two_float.data[1] = enable ? 1.0f : 0.0f;
        can_bridge->Send(id, data);
    }
}

osThreadId_t liftTaskHandle = nullptr;

void liftTask(void* arg) {
    UNUSED(arg);

    while (true) {
        controller::I6xState rc{};
        const bool online = robot_running(robot) && read_sbus(rc);
        const bool enable = online && rc.sw_d == controller::TwoPositionSwitch::Up;
        const float speed = enable ? (rc.channels[5] / 660.0f) * kLiftSpeed : 0.0f;

        send_lift_command(speed, enable);
        osDelay(10);
    }
}

