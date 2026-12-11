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
    struct Calibration {
        float gain;
        float bias;
    };
    struct Tuning {
        float max_cap_voltage;
        float default_referee_power;
        uint32_t comm_timeout_ms;
        float adc_filter_alpha;
        uint32_t ntc_over_temp_raw;
        uint32_t ntc_recover_raw;
        uint32_t buzzer_duty_percent;
    };
    struct DeviceConfig {
        uint32_t sn;
        const char* serial;
        uint32_t revision;
        Calibration calibration[5];  // V_A, V_B, I_REFEREE, I_A, I_B
        Tuning tuning;
    };
    extern const DeviceConfig* g_config;
    bool SelectDeviceConfig(uint32_t sn);
}  // namespace zhurong
