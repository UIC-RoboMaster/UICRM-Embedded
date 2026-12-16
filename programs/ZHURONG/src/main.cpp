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

#include "main.h"

#include "analog_frontend.h"
#include "bsp_os.h"
#include "buzzer.h"
#include "can_comm.h"
#include "cmsis_os.h"
#include "device_config.h"
#include "serial_number.h"
#include "tim.h"
#ifdef ZHURONG_BENCH
#include "bench_control.h"
#endif

void RM_RTOS_Init() {
    bsp::SetHighresClockTimer(&htim2);
    zhurong::DisableOutputs();
    const volatile uint32_t* chip_uid = reinterpret_cast<const volatile uint32_t*>(0x1FFFF7ACU);
    uint32_t uid[3];
    for (unsigned i = 0; i < 3; ++i) {
        uid[i] = chip_uid[i];
        zhurong::g_monitor.uid[i] = uid[i];
    }
    const uint32_t sn = zhurong::SerialNumber(uid);
    const bool registered = zhurong::SelectDeviceConfig(sn);
    zhurong::g_monitor.sn = sn;
    zhurong::g_monitor.registered = registered;
    zhurong::g_monitor.revision = zhurong::g_config->revision;
#ifdef ZHURONG_BENCH
    zhurong::bench::InitDeadTime();  // before the HRTIM counters start
#endif
    zhurong::StartAnalogFrontend();
    zhurong::InitCan();
    driver::Buzzer buzzer(&htim1, 1, 1000000, zhurong::g_config->tuning.buzzer_duty_percent);
    for (unsigned i = 0; i < (registered ? 1U : 3U); ++i) {
        buzzer.SingTone(driver::BuzzerNote::Do1H);
        HAL_Delay(80);
        buzzer.Off();
        HAL_Delay(80);
    }
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);
    bool over_temp = false;
    while (true) {
        const uint32_t now = HAL_GetTick();
#ifdef ZHURONG_BENCH
        zhurong::bench::TaskCheck(now);
#endif
        const auto sample = zhurong::ReadMonitor();
        const auto control = zhurong::ReadControl(now);
        const auto& tuning = zhurong::g_config->tuning;
        if (over_temp) {
            if (sample.ntc_raw > tuning.ntc_recover_raw)
                over_temp = false;
        } else if (sample.ntc_raw < tuning.ntc_over_temp_raw) {
            over_temp = true;
        }
        const uint8_t errors = over_temp ? 0x10 : 0;
        const bool error_on = !sample.registered || (errors != 0 && now % 200 < 100);
        HAL_GPIO_WritePin(LED_ERR_GPIO_Port, LED_ERR_Pin, error_on ? GPIO_PIN_RESET : GPIO_PIN_SET);
        // Original requested-but-disabled indication: steady on.
        HAL_GPIO_WritePin(LED_STAT_GPIO_Port, LED_STAT_Pin, control.enable_dcdc ? GPIO_PIN_RESET : GPIO_PIN_SET);
        zhurong::SendCan(now, sample, errors, control);
        osDelay(1);
    }
}
