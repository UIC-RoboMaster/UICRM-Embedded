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

#pragma once

#include <cstdint>

namespace zhurong {
    // All fields are 32-bit words; see docs/calibration.md for debugger offsets.
    struct Monitor {
        uint32_t uid[3];
        uint32_t sn;
        uint32_t registered;
        uint32_t revision;
        float adc_average[6];  // I_A, I_REFEREE, V_A, I_B, V_B, NTC
        float v_a;
        float v_b;
        float i_referee;
        float i_a;
        float i_b;
        float ntc_raw;
        float i_chassis;
        float p_referee;
        float p_a;
        float p_b;
        float efficiency;
        float cap_charge;  // Accumulated I_B samples, like the original; divide by 36000 for C.
        uint32_t sample_count;
    };
    extern volatile Monitor g_monitor;
    void DisableOutputs();
    void StartAnalogFrontend();
    void UpdateAnalogFrontend();
    Monitor ReadMonitor();
}  // namespace zhurong
