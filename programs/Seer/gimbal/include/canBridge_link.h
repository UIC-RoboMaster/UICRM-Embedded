#pragma once

#include <stdint.h>

// Seer 云台与底盘共用的通信配置。
namespace chassis_link {
    namespace address {
        constexpr uint8_t gimbal = 0x51;
        constexpr uint8_t chassis = 0x52;
    }

    namespace feedback {
        constexpr uint32_t send_period_ms = 10;  // 底盘发送实测反馈
        constexpr uint32_t timeout_ms = 50;      // 云台接收反馈的有效期
    }

    namespace heartbeat {
        constexpr uint32_t send_period_ms = 200;  // 两端各自发送心跳
        constexpr uint32_t timeout_ms = 1000;     // 两端接收心跳的有效期
    }

    namespace command {
        constexpr uint32_t timeout_ms = 100;  // 底盘接收运动指令的有效期
    }

    namespace power {
        constexpr uint32_t timeout_ms = 250;  // 底盘接收功率参数的有效期
    }
}  // namespace chassis_link
