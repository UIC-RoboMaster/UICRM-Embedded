#include "bench_control.h"

#include <cstddef>
#include <cstring>

#include "analog_frontend.h"
#include "device_config.h"
#include "hrtim.h"

namespace zhurong::bench {
    static_assert(offsetof(Command, clear_fault) == 16 && offsetof(Command, va_min) == 20 &&
                  offsetof(Command, out_mask) == 24);
    static_assert(offsetof(State, ticks) == 32 && offsetof(State, wd_ready) == 56 && sizeof(State) == 124);

    volatile Command g_cmd = {0, kOff, 0.07f, 6.0f, 0, 10.0f, 0xF};
    volatile State g_state = {};

    namespace {
        // Bench runs the master repetition at 16 periods (InitControlRate): 288 kHz / 16 = 18 kHz control ISR,
        // budget 4000 CPU cycles. The 36 kHz rate (repetition 8) left no margin for the full control path.
        constexpr uint32_t kMasterRepetition = 15;
        // ADC1 trigger (timer A CMP2). Must not coincide with ADC2 (timer B CMP2 = master 15872): simultaneous
        // conversions made ADC2 overrun even with outputs off. 10500 + 3 ranks x 278 ns (3840 counts) ends at
        // 14340, before ADC2 starts, and stays clear of the phase A edges (A pulse <= 6560..9440 at ratio 0.2,
        // B low pulse 7200..8800).
        constexpr uint32_t kAdc1TriggerCount = 10500;
        constexpr uint32_t kTicksPerSecond = 18000;
        constexpr uint32_t kTimeoutTicks = kTicksPerSecond / 10;  // 100 ms
        constexpr float kIMax = 6.0f;             // filtered, 2 consecutive ticks
        constexpr uint32_t kOcTicks = 2;
        constexpr float kIFast = 8.0f;  // unfiltered, single tick
        constexpr float kVaMinLo = 8.0f;
        constexpr float kVaMax = 27.0f;
        constexpr float kVbAbsMax = 26.0f;
        constexpr float kPMax = 100.0f;
        constexpr float kIRefereeReverse = -0.3f;  // current back into the supply
        constexpr float kIbReverse = -0.5f;        // B->A in buck-only phase A
        constexpr float kRatioMaxPhaseA = 0.2f;
        constexpr float kSlewPerTick = 0.001f / (kTicksPerSecond / 100);  // 0.001 per 10 ms
        constexpr float kAdcSat = 4090.0f;
        constexpr float kVbPreBiasMargin = 0.25f;  // allowed V_B above va * kRatioMin for a min-ratio start
        constexpr float kVaEmptyStartMax = 20.0f;  // low-voltage start only allowed up to this V_A (18 V bench)
        constexpr float kPinTestVMax = 1.0f;       // kPinTest: V_A and V_B must both stay below this

        // HRTIM timing: f_HRTIM = 144 MHz x 32 = 4.608 GHz -> 0.2170 ns/clk, PER = 16000.
        constexpr float kPeriodNs = 16000.0f * (1e9f / 4.608e9f);  // 3472.2 ns
        // Dead time 116 clk, DTPRSC = 0 -> 0.868 ns/clk -> 100.69 ns. Rising and falling, sign +, no locks.
        constexpr uint32_t kDeadTime = 116;
        constexpr uint32_t kDtValue = kDeadTime | (kDeadTime << 16);
        constexpr float kDeadTimeNs = kDeadTime * 0.868f;
        // Minimum pulse = dead time + 100 ns margin = 200.69 ns.
        constexpr float kMinPulseNs = kDeadTimeNs + 100.0f;
        constexpr float kDutyAScale = 0.9f;  // duty_a = 0.9 * ratio, upper-switch pulse = duty_a * T
        constexpr float kDutyB = 0.9f;       // B leg: lower-switch pulse = (1 - 0.9) * T = 347.2 ns
        // duty_a >= 200.69 / 3472.2 = 0.0578  ->  ratio >= 0.0578 / 0.9 = 0.0642.
        constexpr float kRatioMin = (kMinPulseNs / kPeriodNs) / kDutyAScale;
        static_assert((1.0f - kDutyB) * kPeriodNs >= kMinPulseNs, "B-leg low pulse too short");
        constexpr uint32_t kFaultPermanent = kFaultDeadTime | kFaultAdcOverrun;  // only a reset clears these

        constexpr float kHalfPeriod = 8000.0f;  // HRTIM period 16000
        constexpr uint32_t kArmTicks = 2;
        constexpr uint32_t kAllOutputs = HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2 | HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2;

        uint32_t last_hb = 0;
        uint32_t oc_count = 0;
        uint32_t start_tick = 0;  // tick of the last start request, for the fault snapshot
        constexpr uint32_t kFaultNoFeed = kFaultStall | kFaultAdcOverrun;  // faults that stop IWDG feeding
        constexpr uint32_t kRetainedMagic = 0xB007FA17U;
        constexpr uint32_t kTraceArmed = 0x7ACE0A11U;
        constexpr uint32_t kTraceFrozen = 0x7ACEF0F0U;
        constexpr uint32_t kBootCfgMagic = 0xF5EC0000U;  // low 16 bits = switching frequency divider
        constexpr uint32_t kCfg144k = 0x1;      // boot_cfg bit0
        constexpr uint32_t kCfgKeepTrig = 0x2;  // boot_cfg bit1
        constexpr uint32_t kCfgAdc2Smp = 0x4;   // boot_cfg bit2
        constexpr uint32_t kAdc2SmpMask = ADC_SMPR1_SMP7 | ADC_SMPR1_SMP8 | ADC_SMPR1_SMP9;
        constexpr uint32_t kAdc2Smp195 = ADC_SMPR1_SMP7_2 | ADC_SMPR1_SMP8_2 | ADC_SMPR1_SMP9_2;  // 0b100 each
        constexpr uint32_t kTraceEntries = 128;          // power of two
        struct TraceEntry {
            uint16_t tick;     // g_state.ticks low 16 bits
            uint16_t avg[6];   // adc_average[0..5] rounded, clamped to 0..65535
            uint8_t cndtr1;    // DMA1 channel 1/2 CNDTR
            uint8_t cndtr2;
            uint8_t adc1_isr;  // low 8 bits of ADC1/ADC2 ISR read at the top of the tick
            uint8_t adc2_isr;
            uint8_t flags;     // bit0 outputs_on, bit1 fault != 0, bit2 ADC1 OVR, bit3 ADC2 OVR
            uint8_t pad;
        };
        static_assert(sizeof(TraceEntry) == 20);
        // CCMRAM 0x10000000, read over SWD. Layout (words): magic, fault, then RetainedSnap.
        struct Retained {
            uint32_t magic;
            uint32_t fault;
            // First latch of the boot (written while fault == 0), survives the IWDG reset.
            uint32_t seq;        // +0x08 incremented per write, 0 never written
            uint32_t s_fault;    // +0x0C first fault bit(s)
            uint32_t s_mode;     // +0x10
            uint32_t s_on;       // +0x14
            uint32_t s_dt;       // +0x18 ISR ticks since the start request
            uint32_t s_ticks;    // +0x1C
            uint32_t s_adc1_isr; // +0x20 ADC1->ISR / ADC2->ISR at the latch
            uint32_t s_adc2_isr; // +0x24
            uint32_t s_cndtr1;   // +0x28 DMA1 channel 1/2 CNDTR (24 = at buffer start)
            uint32_t s_cndtr2;   // +0x2C
            float s_avg[6];      // +0x30 adc_average[0..5] of that tick
            uint16_t s_buf1[24]; // +0x48 raw ADC1 DMA buffer
            uint16_t s_buf2[24]; // +0x78 raw ADC2 DMA buffer
            // Pre-fault trace ring. Host arms it by writing kTraceArmed to trace_ctl (and trace_idx = 0).
            uint32_t trace_ctl;     // +0xA8 kTraceArmed: recording, kTraceFrozen: stopped at the first latch
            uint32_t trace_idx;     // +0xAC free-running index of the next entry (entry = idx & 127)
            uint32_t boot_cfg;      // +0xB0 host-written: kBootCfgMagic | bits (1: 144 kHz, 2: keep ADC1 trigger, 4: ADC2 19.5 cyc)
            uint32_t boot_applied;  // +0xB4 firmware-written readback of the applied clock config
            TraceEntry trace[kTraceEntries];  // +0xB8
        };
        static_assert(offsetof(Retained, s_avg) == 0x30 && offsetof(Retained, s_buf1) == 0x48 &&
                      offsetof(Retained, s_buf2) == 0x78 && offsetof(Retained, trace_ctl) == 0xA8 &&
                      offsetof(Retained, trace_idx) == 0xAC && offsetof(Retained, boot_cfg) == 0xB0 &&
                      offsetof(Retained, boot_applied) == 0xB4 && offsetof(Retained, trace) == 0xB8 &&
                      sizeof(Retained) == 0xB8 + 20 * kTraceEntries);
        __attribute__((section(".ccmram"))) volatile Retained retained;  // NOLOAD: survives a reset
        bool freeze_pending = false;  // set by the first latch while armed, consumed by RecordTrace
        uint32_t tick_adc1_isr = 0;   // ADC1/ADC2 ISR read at the top of the tick, before any clearing
        uint32_t tick_adc2_isr = 0;
        uint32_t arm = 0;
        bool hot = false;
        uint32_t wd_ms = 0;
        uint32_t wd_ticks = 0;
        uint32_t wd_tc1 = 0;  // DMA completion counts / ticks at the last observed progress
        uint32_t wd_tc2 = 0;
        uint32_t wd_progress_ms = 0;
        bool wd_started = false;  // IWDG configured successfully
        constexpr uint32_t kStallMs = 4;
        // ADC DMA transfer-complete counts, polled in OnControlTick (DMA IRQs are disabled).
        // hadc1 -> DMA1 channel 1, hadc2 -> DMA1 channel 2 (see adc.c).
        volatile uint32_t adc1_tc = 0;
        volatile uint32_t adc2_tc = 0;

        float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
        float Abs(float x) { return x < 0 ? -x : x; }
        bool Finite(float x) {
            uint32_t b;
            std::memcpy(&b, &x, sizeof b);
            return (b & 0x7F800000U) != 0x7F800000U;
        }

        void Off() {
            DisableOutputs();
            g_state.outputs_on = 0;
            arm = 0;
            oc_count = 0;
        }

        void Latch(uint32_t fault) {
            if (g_state.fault == 0) {
                g_state.snap_fault = fault;
                g_state.snap_on = g_state.outputs_on;
                g_state.snap_dt = g_state.ticks - start_tick;
                g_state.snap_va = g_state.va_raw;
                g_state.snap_vb = g_state.vb_raw;
                g_state.snap_ia = g_state.i_a_fast;
                g_state.snap_ib = g_state.i_b_fast;
                g_state.snap_ir = g_monitor.i_referee;
                retained.s_fault = fault;
                retained.s_mode = g_cmd.mode | (g_cmd.out_mask << 8);  // mode | out_mask << 8
                retained.s_on = g_state.outputs_on;
                retained.s_dt = g_state.ticks - start_tick;
                retained.s_ticks = g_state.ticks;
                retained.s_adc1_isr = tick_adc1_isr;  // read before the OVR clear of this tick
                retained.s_adc2_isr = tick_adc2_isr;
                if (retained.trace_ctl == kTraceArmed)
                    freeze_pending = true;  // RecordTrace freezes after recording this tick
                retained.s_cndtr1 = DMA1_Channel1->CNDTR;
                retained.s_cndtr2 = DMA1_Channel2->CNDTR;
                for (unsigned i = 0; i < 6; ++i)
                    retained.s_avg[i] = g_monitor.adc_average[i];
                const volatile uint16_t* b1 = AdcBuffer(0);
                const volatile uint16_t* b2 = AdcBuffer(1);
                for (unsigned i = 0; i < 24; ++i) {
                    retained.s_buf1[i] = b1[i];
                    retained.s_buf2[i] = b2[i];
                }
                retained.seq = retained.seq + 1;
            }
            Off();
            g_state.fault = g_state.fault | fault;
        }

        uint16_t ToU16(float v) {
            return v > 0.0f ? (v < 65535.0f ? static_cast<uint16_t>(v + 0.5f) : 65535U) : 0U;  // NaN -> 0
        }

        // One entry per control tick, called at the end of the tick (also after a latch of this tick).
        void RecordTrace() {
            if (retained.trace_ctl != kTraceArmed) {
                freeze_pending = false;
                return;
            }
            const uint32_t idx = retained.trace_idx;
            volatile TraceEntry& e = retained.trace[idx & (kTraceEntries - 1)];
            e.tick = static_cast<uint16_t>(g_state.ticks);
            for (unsigned i = 0; i < 6; ++i)
                e.avg[i] = ToU16(g_monitor.adc_average[i]);
            e.cndtr1 = static_cast<uint8_t>(DMA1_Channel1->CNDTR);
            e.cndtr2 = static_cast<uint8_t>(DMA1_Channel2->CNDTR);
            e.adc1_isr = static_cast<uint8_t>(tick_adc1_isr);
            e.adc2_isr = static_cast<uint8_t>(tick_adc2_isr);
            e.flags = static_cast<uint8_t>((g_state.outputs_on & 1U) | (g_state.fault != 0 ? 2U : 0U) |
                                           ((tick_adc1_isr & ADC_ISR_OVR) ? 4U : 0U) |
                                           ((tick_adc2_isr & ADC_ISR_OVR) ? 8U : 0U));
            e.pad = 0;
            retained.trace_idx = idx + 1;
            if (freeze_pending) {
                freeze_pending = false;
                retained.trace_ctl = kTraceFrozen;
            }
        }

        void WriteDuty(float da, float db) {
            g_state.duty_a = da;
            g_state.duty_b = db;
            auto& ta = HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_A];
            auto& tb = HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_B];
            ta.CMP1xR = static_cast<uint32_t>(kHalfPeriod * (1.0f - da));
            ta.CMP3xR = static_cast<uint32_t>(kHalfPeriod * (1.0f + da));
            tb.CMP1xR = static_cast<uint32_t>(kHalfPeriod * (1.0f - db));
            tb.CMP3xR = static_cast<uint32_t>(kHalfPeriod * (1.0f + db));
        }

        // IWDG by registers (no HAL handle, RAM is tight): LSI 40 kHz / 4, reload 499 -> ~50 ms.
        bool StartWatchdog() {
            // Explicitly keep the IWDG running while halted: never halt with power applied. A halted core
            // cannot update HRTIM, so the watchdog must still reset the MCU. HRTIM is not frozen either.
            DBGMCU->APB1FZ &= ~DBGMCU_APB1_FZ_DBG_IWDG_STOP;
            IWDG->KR = 0xCCCCU;
            IWDG->KR = 0x5555U;
            IWDG->PR = 0;
            IWDG->RLR = 499;
            for (uint32_t i = 0; i < 200000 && IWDG->SR != 0; ++i) {
            }
            if (IWDG->SR != 0)
                return false;  // PVU/RVU never cleared: report failure, caller keeps wd_ready = 0
            IWDG->KR = 0xAAAAU;
            return true;
        }
    }  // namespace

    // Must run before the HRTIM counters start (called from RM_RTOS_Init before StartAnalogFrontend).
    void InitDeadTime() {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  // DWT cycle counter for ISR timing
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        // Control ISR rate: master repetition 7 -> 15 (bench only, hrtim.c untouched). Counters are not running
        // yet; the software update moves the preloaded MREPR into the active register.
        if (retained.magic == kRetainedMagic)
            g_state.prev_fault = retained.fault;
        retained.magic = 0;
        // A/B experiment switches chosen by the host via CCMRAM (boot_cfg survives the reset). Valid only with
        // (boot_cfg & 0xFFFF0000) == kBootCfgMagic, otherwise all bits are 0 (default behaviour):
        //   bit0 (kCfg144k): 144 kHz switching. CKPSC x32 -> x16 for master, A and B with the same PER/CMP counts,
        //        so all duty math, ADC trigger positions and kHalfPeriod stay valid. MREP 7 keeps the control ISR
        //        at 18 kHz. The dead time prescaler is independent of CKPSC. kRatioMin stays computed for 288 kHz:
        //        real pulses are twice as long at 144 kHz, so the minimum ratio is only more conservative. CKPSC
        //        may only change while the counters are not enabled (true here), and the compare values in use
        //        (>= 800, <= 15872) satisfy the minimum of 3 fHRTIM clocks (48 counts at x16).
        //   bit1 (kCfgKeepTrig): keep the ADC1 trigger (timer A CMP2) at the hrtim.c value 7872.
        //   bit2 (kCfgAdc2Smp): ADC2 sample time 19.5 cycles (SMP code 0b100) for CH7, CH9, CH8 (SMPR1).
        //        InitDeadTime runs in RM_RTOS_Init (MX_FREERTOS_Init in main.c), after MX_ADC2_Init and before
        //        StartAnalogFrontend (calibration, DMA start), so ADSTART is still 0.
        // boot_applied = kBootCfgMagic | applied bits read back from hardware | MREP readback << 8.
        // A power-on reset clears the CCMRAM host setting. Default: ADC1 at kAdc1TriggerCount (staggered from
        // ADC2) plus the longer ADC2 sample time, both of which removed the ADC2 overrun on their own.
        const uint32_t cfg = (retained.boot_cfg & 0xFFFF0000U) == kBootCfgMagic ? (retained.boot_cfg & 7U)
                                                                               : kCfgAdc2Smp;
        uint32_t mrep = kMasterRepetition;
        if (cfg & kCfg144k) {
            HRTIM1->sMasterRegs.MCR = (HRTIM1->sMasterRegs.MCR & ~HRTIM_MCR_CK_PSC) | HRTIM_MCR_CK_PSC_0;
            auto& ta = HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_A];
            auto& tb = HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_B];
            ta.TIMxCR = (ta.TIMxCR & ~HRTIM_TIMCR_CK_PSC) | HRTIM_TIMCR_CK_PSC_0;
            tb.TIMxCR = (tb.TIMxCR & ~HRTIM_TIMCR_CK_PSC) | HRTIM_TIMCR_CK_PSC_0;
            mrep = 7;
        }
        HRTIM1->sMasterRegs.MREP = mrep;
        // ADC1 (I_A, I_REF, V_A) trigger = timer A CMP2. hrtim.c puts it at 7872, right inside the A and B
        // switching edges at low duty (A edges ~7530/8470, B low pulse at A count 7200..8800). Move it to
        // kAdc1TriggerCount, between the phase A edges and the ADC2 trigger.
        // With kCfgKeepTrig the write is skipped. The software updates stay unconditional as before.
        if (!(cfg & kCfgKeepTrig))
            HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_A].CMP2xR = kAdc1TriggerCount;
        HRTIM1->sCommonRegs.CR2 |= HRTIM_CR2_MSWU | HRTIM_CR2_TASWU;
        if ((cfg & kCfgAdc2Smp) && (ADC2->CR & ADC_CR_ADSTART) == 0)
            ADC2->SMPR1 = (ADC2->SMPR1 & ~kAdc2SmpMask) | kAdc2Smp195;
        g_state.mrep = HRTIM1->sMasterRegs.MREP;
        g_state.adc1_trig = HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_A].CMP2xR;
        const uint32_t cka = HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_A].TIMxCR & HRTIM_TIMCR_CK_PSC;
        const uint32_t ckm = HRTIM1->sMasterRegs.MCR & HRTIM_MCR_CK_PSC;
        uint32_t applied = 0;
        if (cka == HRTIM_TIMCR_CK_PSC_0 && ckm == HRTIM_MCR_CK_PSC_0)
            applied |= kCfg144k;
        if (g_state.adc1_trig == 7872)
            applied |= kCfgKeepTrig;
        if ((ADC2->SMPR1 & kAdc2SmpMask) == kAdc2Smp195)
            applied |= kCfgAdc2Smp;
        retained.boot_applied = kBootCfgMagic | applied | (g_state.mrep << 8);
        auto& dta = HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_A].DTxR;
        auto& dtb = HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_B].DTxR;
        dta = kDtValue;
        dtb = kDtValue;
        const uint32_t ra = dta;
        const uint32_t rb = dtb;
        g_state.dtr_a = ra;
        g_state.dtr_b = rb;
        if (ra != kDtValue || rb != kDtValue)
            g_state.fault = g_state.fault | kFaultDeadTime;
    }

    void OnIsrOverrun() { Latch(kFaultIsrOverrun); }

    void TaskCheck(uint32_t now_ms) {
        if (now_ms == wd_ms)
            return;  // at most once per ms: 18 ISR ticks per check
        wd_ms = now_ms;
        if (!wd_started) {
            wd_started = StartWatchdog();  // on failure retry next ms, wd_ready stays 0
            wd_ticks = g_state.ticks;
            wd_tc1 = adc1_tc;
            wd_tc2 = adc2_tc;
            wd_progress_ms = now_ms;
            return;
        }
        const uint32_t ticks = g_state.ticks;
        const uint32_t t1 = adc1_tc;
        const uint32_t t2 = adc2_tc;
        // Progress = ticks and both ADC DMA completion counts all advanced since the last progress.
        if (ticks != wd_ticks && t1 != wd_tc1 && t2 != wd_tc2) {
            wd_ticks = ticks;
            wd_tc1 = t1;
            wd_tc2 = t2;
            wd_progress_ms = now_ms;
            if (g_state.wd_ready == 0)
                g_state.wd_ready = 1;
        }
        if (now_ms - wd_progress_ms >= kStallMs) {
            // No progress for the whole window: latch and stop feeding, the IWDG resets the MCU.
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            Latch(kFaultStall);
            if (retained.trace_ctl == kTraceArmed)
                retained.trace_ctl = kTraceFrozen;
            __set_PRIMASK(mask);
        }
        // A debugger attach (OpenOCD stm32f3x.cfg examine-end) sets DBG_IWDG_STOP again, and DBGMCU is only
        // cleared by power-on reset. Re-clear it on every check (also after a stall latch) so a halted core
        // is still reset by the IWDG.
        DBGMCU->APB1FZ &= ~DBGMCU_APB1_FZ_DBG_IWDG_STOP;
        if ((g_state.fault & kFaultNoFeed) != 0) {
            // Keep the reason across the IWDG reset (CCMRAM is not cleared at startup).
            retained.fault = g_state.fault;
            retained.magic = kRetainedMagic;
        } else {
            IWDG->KR = 0xAAAAU;
            g_state.wd_feeds = g_state.wd_feeds + 1;
        }
    }

    static void ControlTick() {
        g_state.ticks = g_state.ticks + 1;
        tick_adc1_isr = ADC1->ISR;  // read once, before any clearing
        tick_adc2_isr = ADC2->ISR;

        // Poll ADC DMA flags (DMA IRQs are disabled; clearing TC does not affect circular mode).
        // IFCR bit positions equal the ISR flag positions, so the seen bits are written back to clear them.
        const uint32_t dma_isr = DMA1->ISR;
        const uint32_t dma_seen = dma_isr & (DMA_ISR_TCIF1 | DMA_ISR_TCIF2 | DMA_ISR_TEIF1 | DMA_ISR_TEIF2);
        if (dma_seen != 0)
            DMA1->IFCR = dma_seen;
        if (dma_seen & DMA_ISR_TCIF1)
            adc1_tc = adc1_tc + 1;
        if (dma_seen & DMA_ISR_TCIF2)
            adc2_tc = adc2_tc + 1;
        if (dma_seen & (DMA_ISR_TEIF1 | DMA_ISR_TEIF2))
            Latch(kFaultBadSample);
        // ADC overrun: the DMA rank alignment can no longer be trusted (checked in every mode).
        if ((tick_adc1_isr | tick_adc2_isr) & ADC_ISR_OVR) {
            ADC1->ISR = ADC_ISR_OVR;
            ADC2->ISR = ADC_ISR_OVR;
            Latch(kFaultAdcOverrun);
        }

        const auto* c = g_config->calibration;
        const float va = c[0].gain * g_monitor.adc_average[2] + c[0].bias;
        const float vb = c[1].gain * g_monitor.adc_average[4] + c[1].bias;
        // Unfiltered currents from the same ADC averages UpdateAnalogFrontend used.
        const float ia_fast = c[3].gain * g_monitor.adc_average[0] + c[3].bias;
        const float ib_fast = c[4].gain * g_monitor.adc_average[3] + c[4].bias;
        g_state.va_raw = va;
        g_state.vb_raw = vb;
        g_state.i_a_fast = ia_fast;
        g_state.i_b_fast = ib_fast;

        const uint32_t hb = g_cmd.heartbeat;
        if (hb != last_hb) {
            last_hb = hb;
            g_state.hb_age = 0;
        } else if (g_state.hb_age < 0xFFFFFFFFU) {
            g_state.hb_age = g_state.hb_age + 1;
        }

        const auto& tuning = g_config->tuning;
        const float ntc = g_monitor.ntc_raw;
        if (hot) {
            if (ntc > tuning.ntc_recover_raw)
                hot = false;
        } else if (ntc < tuning.ntc_over_temp_raw) {
            hot = true;
        }

        const uint32_t mode = g_cmd.mode;
        const bool dry = mode == kDryRun;
        const bool pin_test = mode == kPinTest;
        const bool cmd_on = mode == kOpenLoop || dry || pin_test;
        const bool want = cmd_on && g_state.wd_ready != 0;  // watchdog not ready: same as mode 0, no latch
        if (g_cmd.clear_fault != 0) {
            g_cmd.clear_fault = 0;
            if (!cmd_on && !hot)
                g_state.fault = g_state.fault & kFaultPermanent;
        }

        if (!want) {
            Off();
            // Track the real conversion ratio for display.
            g_state.ratio_now = va > 1.0f ? Clamp(vb / va, kRatioMin, kRatioMaxPhaseA) : kRatioMin;
            return;
        }

        // Enable request with a stale heartbeat: refuse and stay off, no latch. It starts once the host refreshes.
        const bool starting = g_state.outputs_on == 0 && arm == 0;
        if (starting && g_state.hb_age > kTimeoutTicks) {
            Off();
            return;
        }

        const float ratio_cmd = g_cmd.ratio;
        const float vb_max_cmd = g_cmd.vb_max;
        const float va_min_cmd = g_cmd.va_min;
        const uint32_t out_mask = g_cmd.out_mask;
        if (!Finite(ratio_cmd) || !Finite(vb_max_cmd) || !Finite(va_min_cmd) || ratio_cmd < kRatioMin ||
            ratio_cmd > kRatioMaxPhaseA || out_mask == 0 || (out_mask & ~kAllOutputs) != 0)
            Latch(kFaultBadCmd);
        if (!starting && out_mask != g_state.out_mask)
            Latch(kFaultBadCmd);  // mask may only change while the outputs are off

        const float ia = g_monitor.i_a;
        const float ib = g_monitor.i_b;
        const float ir = g_monitor.i_referee;
        bool bad = !Finite(va) || !Finite(vb) || !Finite(ia_fast) || !Finite(ib_fast) || !Finite(ia) || !Finite(ib) ||
                   !Finite(ir) || !Finite(ntc);
        for (unsigned i = 0; i < 5; ++i) {  // voltage/current channels only; NTC (index 5) excluded
            if (!(g_monitor.adc_average[i] < kAdcSat))  // saturated (also catches NaN)
                bad = true;
        }
        if (bad)
            Latch(kFaultBadSample);

        // Peaks are frozen once a fault is latched (Off() makes every later tick look like a new start).
        if (g_state.fault == 0) {
            if (starting) {
                start_tick = g_state.ticks;
                g_state.pk_va_min = va;
                g_state.pk_ib_max = ib_fast;
            } else {
                if (va < g_state.pk_va_min)
                    g_state.pk_va_min = va;
                if (ib_fast > g_state.pk_ib_max)
                    g_state.pk_ib_max = ib_fast;
            }
        }

        if (!starting && g_state.hb_age > kTimeoutTicks)
            Latch(kFaultTimeout);
        if (Abs(ia_fast) > kIFast || Abs(ib_fast) > kIFast)
            Latch(kFaultOverCurrent);
        if (Abs(ia) > kIMax || Abs(ib) > kIMax) {
            if (++oc_count >= kOcTicks)
                Latch(kFaultOverCurrent);
        } else {
            oc_count = 0;
        }
        if (pin_test) {
            if (!(va < kPinTestVMax) || !(vb < kPinTestVMax))  // bus must stay unpowered
                Latch(kFaultVaRange);
        } else if (va < Clamp(va_min_cmd, kVaMinLo, kVaMax) || va > kVaMax) {
            Latch(kFaultVaRange);
        }
        if (vb > Clamp(vb_max_cmd, 0.0f, kVbAbsMax))
            Latch(kFaultVbOver);
        if (vb * ib > kPMax)
            Latch(kFaultOverPower);
        if (hot)
            Latch(kFaultOverTemp);
        if (ir < kIRefereeReverse || ib < kIbReverse)
            Latch(kFaultReverse);
        if (g_state.fault != 0) {
            Off();
            return;
        }

        // Start-up precheck: never enable unless the start ratio matches reality (refuse, never clamp).
        if (starting) {
            if (HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_A].DTxR != kDtValue ||
                HRTIM1->sTimerxRegs[HRTIM_TIMERINDEX_TIMER_B].DTxR != kDtValue) {
                Latch(kFaultDeadTime);
                return;
            }
            g_state.out_mask = out_mask;
            const float real = pin_test ? 0.0f : vb / va;  // va >= 8 V here unless pin test
            if (pin_test) {
                g_state.ratio_now = kRatioMin;
            } else if (real >= kRatioMin && real <= kRatioMaxPhaseA) {
                g_state.ratio_now = real;
            } else if (va <= kVaEmptyStartMax && vb <= va * kRatioMin + kVbPreBiasMargin) {
                // Near-empty cap (residual pre-bias below the minimum ratio): low-voltage start only,
                // from the legal minimum ratio. Step at most kVbPreBiasMargin above the real ratio.
                g_state.ratio_now = kRatioMin;
            } else {
                Latch(kFaultPrecheck);
                return;
            }
        }

        float r = g_state.ratio_now;
        if (pin_test)
            r = kRatioMin;  // fixed, ignores the ratio command
        else
            r = ratio_cmd > r ? (ratio_cmd - r > kSlewPerTick ? r + kSlewPerTick : ratio_cmd)
                              : (r - ratio_cmd > kSlewPerTick ? r - kSlewPerTick : ratio_cmd);
        g_state.ratio_now = r;

        // Phase A, buck A->B only (ratio < 1), same split as the original updatePWM.
        WriteDuty(kDutyAScale * r, kDutyB);

        if (g_state.outputs_on == 0) {
            // Preloaded compares take effect on the next repetition update.
            if (dry) {
                arm = kArmTicks;  // stay armed, outputs never enabled
            } else if (++arm >= kArmTicks) {
                hhrtim1.Instance->sCommonRegs.OENR = out_mask & kAllOutputs;
                g_state.outputs_on = 1;
            }
        }
    }

    void OnControlTick() {
        ControlTick();
        RecordTrace();  // every return path of ControlTick, after any latch of this tick
    }
}  // namespace zhurong::bench

// Bench-only override of the weak BoardStackOverflowHook in freertos.c.
// Not linked into the production ZHURONG target.
extern "C" void BoardStackOverflowHook(void)
{
    HRTIM1->sCommonRegs.ODISR = 0x0FU;  // all four PWM outputs off
    __disable_irq();
    HRTIM1->sCommonRegs.ODISR = 0x0FU;  // again, in case an ISR re-enabled outputs before IRQs were masked
    while (true) {
    }
}
