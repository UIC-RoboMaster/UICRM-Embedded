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

#include "can_comm.h"

#include <cstring>

#include "bsp_can.h"
#include "device_config.h"

namespace zhurong {
    namespace {
        bsp::CAN* can_bus;
        volatile uint32_t last_rx;
        volatile bool received;
        volatile Control control;

        struct __attribute__((packed)) CommandFrame {
            uint8_t flags;
            uint16_t power;
            uint16_t energy;
            uint8_t reserved[3];
        };
        struct __attribute__((packed)) StatusFrame {
            uint8_t errors;
            float chassis_power;
            uint16_t power_limit;
            uint8_t cap_energy;
        };
        struct __attribute__((packed)) InfoFrame {
            uint32_t sn;
            uint8_t flags;
            uint8_t version;
            uint16_t revision;
        };
        static_assert(sizeof(CommandFrame) == 8 && sizeof(StatusFrame) == 8 && sizeof(InfoFrame) == 8);

        void Receive(const uint8_t data[], void*) {
            CommandFrame command;
            std::memcpy(&command, data, sizeof(command));
            if (command.flags & 2U) {
                DisableOutputs();
                NVIC_SystemReset();
            }
            control.referee_power = command.power < 30 ? 30 : (command.power > 250 ? 250 : command.power);
            control.energy_buffer = command.energy > 300 ? 300 : command.energy;
            control.enable_dcdc = (command.flags & 1U) != 0;
            control.debug_stream = (command.flags & 4U) != 0;
            last_rx = HAL_GetTick();
            received = true;
        }
    }  // namespace

    void InitCan() {
        can_bus = new bsp::CAN(&hcan);
        if (can_bus->RegisterRxCallback(0x061, Receive, nullptr, 8) != 0)
            Error_Handler();
    }

    Control ReadControl(uint32_t now) {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        Control result = {control.referee_power, control.energy_buffer, control.enable_dcdc, control.debug_stream};
        if (!received || now - last_rx >= g_config->tuning.comm_timeout_ms) {
            result.referee_power = g_config->tuning.default_referee_power;
            result.energy_buffer = 50;  // Original ENERGY_BUFFER, joules.
            result.debug_stream = false;
        }
        __set_PRIMASK(mask);
        return result;
    }

    void SendCan(uint32_t now, const Monitor& sample, uint8_t errors, const Control& current) {
        static uint32_t last_info = 0;
        static uint32_t last_debug = 0;
        const float fraction =
            sample.v_b * sample.v_b / (g_config->tuning.max_cap_voltage * g_config->tuning.max_cap_voltage);
        const StatusFrame status =
            {static_cast<uint8_t>(errors | 0x80U),
             -sample.i_a * sample.v_a + sample.p_referee,
             static_cast<uint16_t>(current.referee_power),
             static_cast<uint8_t>(fraction > 1.0f ? 255 : fraction * 255.0f)};
        can_bus->Transmit(0x051, reinterpret_cast<const uint8_t*>(&status), 8);
        // Offset info from debug frames: at most three frames are queued per iteration.
        if (now - last_info >= 1000 && now - last_debug < 10) {
            const InfoFrame info =
                {sample.sn, static_cast<uint8_t>(sample.registered ? 1 : 0), 1, static_cast<uint16_t>(sample.revision)};
            if (can_bus->Transmit(0x052, reinterpret_cast<const uint8_t*>(&info), 8) == 8)
                last_info = now;
        }
        if (now - last_debug >= 10) {
            last_debug = now;
            if (current.debug_stream) {
                const uint16_t first[4] =
                    {static_cast<uint16_t>(sample.adc_average[0] * 8.0f),
                     static_cast<uint16_t>(sample.adc_average[1] * 8.0f),
                     static_cast<uint16_t>(sample.adc_average[2] * 8.0f),
                     static_cast<uint16_t>(sample.adc_average[3] * 8.0f)};
                const uint16_t second[4] =
                    {static_cast<uint16_t>(sample.adc_average[4] * 8.0f),
                     static_cast<uint16_t>(sample.adc_average[5] * 8.0f),
                     0,
                     0};
                can_bus->Transmit(0x053, reinterpret_cast<const uint8_t*>(first), 8);
                can_bus->Transmit(0x054, reinterpret_cast<const uint8_t*>(second), 8);
            }
        }
    }
}  // namespace zhurong
