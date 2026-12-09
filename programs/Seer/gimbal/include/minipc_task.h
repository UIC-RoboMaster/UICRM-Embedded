/*###########################################################
 # Copyright (c) 2024. BNU-HKBU UIC RoboMaster              #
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

#pragma once
#include "protocol.h"

namespace seer {
    constexpr uint32_t kMiniPCCommandTimeoutMs = 300;

    // Payload of 0x0502; Protocol supplies the existing header and CRC16.
    struct __packed imu_status_t {
        float pitch;
        float roll;
        float upper_yaw;
        float lower_yaw;
        uint8_t roboid;
    };
    static_assert(sizeof(imu_status_t) == 17, "MiniPC IMU payload must be 17 bytes");

    class MiniPCHostUSB : public communication::HostUSB {
      public:
        using communication::HostUSB::HostUSB;
        imu_status_t imu_status{};
        // Keep the referee command IDs and packed payload layouts for MiniPC uploads.
        communication::game_status_t game_status{};
        communication::game_robot_status_t game_robot_status{};

        // Independent packet ages: other MiniPC traffic cannot keep stale control alive.
        bool ReadAutopilot(communication::robot_move_t& command) const;
        bool ReadAutoAim(communication::target_angle_t& command) const;
        void InvalidateControl();

      protected:
        bool ProcessDataRx(int cmd_id, const uint8_t* data, int length) override;
        int ProcessDataTx(int cmd_id, uint8_t* data) override;

      private:
        uint32_t autopilot_rx_ms_ = 0;
        uint32_t autoaim_rx_ms_ = 0;
        bool autopilot_received_ = false;
        bool autoaim_received_ = false;
    };
}

extern seer::MiniPCHostUSB* minipc;

void init_minipc();
