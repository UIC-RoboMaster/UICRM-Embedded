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

#include "analog_frontend.h"

#include <cstddef>

#include "adc.h"
#include "device_config.h"
#include "hrtim.h"
#ifdef ZHURONG_BENCH
#include "bench_control.h"
#endif

namespace zhurong {
    volatile Monitor g_monitor = {};
    // Static SRAM .bss, never CCMRAM (DMA cannot access the main stack).
    alignas(4) static uint16_t adc1_buffer[3 * 8];
    alignas(4) static uint16_t adc2_buffer[3 * 8];
    static_assert(offsetof(Monitor, adc_average) == 24 && sizeof(Monitor) == 100);

    void DisableOutputs() {
        hhrtim1.Instance->sCommonRegs.ODISR = HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2 | HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2;
    }

    void StartAnalogFrontend() {
        DisableOutputs();
        HAL_Delay(100);
        if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
            Error_Handler();
        HAL_Delay(100);
        if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
            Error_Handler();
        HAL_Delay(100);
        if (HAL_ADC_Start_DMA(&hadc1, reinterpret_cast<uint32_t*>(adc1_buffer), 24) != HAL_OK)
            Error_Handler();
        if (HAL_ADC_Start_DMA(&hadc2, reinterpret_cast<uint32_t*>(adc2_buffer), 24) != HAL_OK)
            Error_Handler();
        // HAL starts DMA with interrupt bits enabled; no DMA IRQs are used here.
        __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC | DMA_IT_TE);
        __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_HT | DMA_IT_TC | DMA_IT_TE);
        __HAL_HRTIM_MASTER_CLEAR_IT(&hhrtim1, HRTIM_MASTER_IT_MREP);
        __HAL_HRTIM_MASTER_ENABLE_IT(&hhrtim1, HRTIM_MASTER_IT_MREP);
        if (HAL_HRTIM_WaveformCountStart(
                &hhrtim1,
                HRTIM_TIMERID_MASTER | HRTIM_TIMERID_TIMER_A | HRTIM_TIMERID_TIMER_B
            ) != HAL_OK)
            Error_Handler();
    }

    void UpdateAnalogFrontend() {
        const volatile uint16_t* buffers[] = {adc1_buffer, adc2_buffer};
        for (unsigned adc = 0; adc < 2; ++adc) {
            for (unsigned rank = 0; rank < 3; ++rank) {
                uint32_t sum = 0;
                for (unsigned i = rank; i < 24; i += 3)
                    sum += buffers[adc][i];
                g_monitor.adc_average[adc * 3 + rank] = sum * 0.125f;
            }
        }
        const auto* c = g_config->calibration;
        const float va = c[0].gain * g_monitor.adc_average[2] + c[0].bias;
        const float vb = c[1].gain * g_monitor.adc_average[4] + c[1].bias;
        g_monitor.v_a = va < 0.4f ? 0.4f : va;
        g_monitor.v_b = vb < 0.4f ? 0.4f : vb;
        const float alpha = g_config->tuning.adc_filter_alpha;
        g_monitor.i_referee =
            alpha * (c[2].gain * g_monitor.adc_average[1] + c[2].bias) + (1.0f - alpha) * g_monitor.i_referee;
        g_monitor.i_a = alpha * (c[3].gain * g_monitor.adc_average[0] + c[3].bias) + (1.0f - alpha) * g_monitor.i_a;
        g_monitor.i_b = alpha * (c[4].gain * g_monitor.adc_average[3] + c[4].bias) + (1.0f - alpha) * g_monitor.i_b;
        g_monitor.ntc_raw = g_monitor.adc_average[5];
        g_monitor.i_chassis = g_monitor.i_referee - g_monitor.i_a;
        g_monitor.p_referee = g_monitor.v_a * g_monitor.i_referee;
        const float pa = g_monitor.v_a * g_monitor.i_a;
        const float pb = g_monitor.v_b * g_monitor.i_b;
        g_monitor.p_a = pa < 0 ? -pa : pa;
        g_monitor.p_b = pb < 0 ? -pb : pb;
        const float large = g_monitor.p_a > g_monitor.p_b ? g_monitor.p_a : g_monitor.p_b;
        const float small = g_monitor.p_a > g_monitor.p_b ? g_monitor.p_b : g_monitor.p_a;
        g_monitor.efficiency = small > 1.0f ? small / large : 0.4f;
        g_monitor.cap_charge = g_monitor.cap_charge + g_monitor.i_b;
        g_monitor.sample_count = g_monitor.sample_count + 1;
    }

#ifdef ZHURONG_BENCH
    const volatile uint16_t* bench::AdcBuffer(unsigned adc) { return adc == 0 ? adc1_buffer : adc2_buffer; }
#endif

    Monitor ReadMonitor() {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        Monitor result;
        // Volatile field-wise copy, one consistent MREP sample.
        for (unsigned i = 0; i < 3; ++i)
            result.uid[i] = g_monitor.uid[i];
        result.sn = g_monitor.sn;
        result.registered = g_monitor.registered;
        result.revision = g_monitor.revision;
        for (unsigned i = 0; i < 6; ++i)
            result.adc_average[i] = g_monitor.adc_average[i];
        result.v_a = g_monitor.v_a;
        result.v_b = g_monitor.v_b;
        result.i_referee = g_monitor.i_referee;
        result.i_a = g_monitor.i_a;
        result.i_b = g_monitor.i_b;
        result.ntc_raw = g_monitor.ntc_raw;
        result.i_chassis = g_monitor.i_chassis;
        result.p_referee = g_monitor.p_referee;
        result.p_a = g_monitor.p_a;
        result.p_b = g_monitor.p_b;
        result.efficiency = g_monitor.efficiency;
        result.cap_charge = g_monitor.cap_charge;
        result.sample_count = g_monitor.sample_count;
        __set_PRIMASK(mask);
        return result;
    }
}  // namespace zhurong

extern "C" void HRTIM1_Master_IRQHandler() {
#ifdef ZHURONG_BENCH
    const uint32_t t0 = DWT->CYCCNT;
#endif
    __HAL_HRTIM_MASTER_CLEAR_IT(&hhrtim1, HRTIM_MASTER_IT_MREP);
    zhurong::UpdateAnalogFrontend();
#ifdef ZHURONG_BENCH
    zhurong::bench::OnControlTick();
    const uint32_t dt = DWT->CYCCNT - t0;
    zhurong::bench::g_state.isr_cyc_last = dt;
    if (dt > zhurong::bench::g_state.isr_cyc_max)
        zhurong::bench::g_state.isr_cyc_max = dt;
    // Conservative detection, not a precise execution-time measurement: MREP is already pending again,
    // meaning the next MREP was not serviced in time (the ISR may have run up to one period, or been delayed).
    if (hhrtim1.Instance->sMasterRegs.MISR & HRTIM_MASTER_IT_MREP)
        zhurong::bench::OnIsrOverrun();
#endif
}
