#pragma once

#include <cstdint>

// Bench-only DCDC control (target ZHURONG_bench). Commands are written over SWD,
// not CAN. All fields are 32-bit words. New fields are appended at the end of the
// structs; the first five Command fields keep their offsets.
namespace zhurong::bench {
    // kDryRun: same control path as kOpenLoop (checks, precheck, duty writes) but never enables the outputs.
    // kPinTest: enables the outputs at the fixed minimum ratio with NO bus voltage, to probe PA8..PA11 / driver
    // inputs and check whether enabling the outputs alone causes ADC overruns. Refused and latched as
    // kFaultVaRange if V_A or V_B exceeds 1 V at any tick; all other protections stay active.
    enum Mode : uint32_t { kOff = 0, kOpenLoop = 1, kDryRun = 2, kPinTest = 3 };

    enum Fault : uint32_t {
        kFaultTimeout = 0x01,      // heartbeat older than 100 ms after enabling
        kFaultOverCurrent = 0x02,  // filtered |I| > 6 A for 2 ticks, or unfiltered |I| > 8 A for 1 tick
        kFaultVaRange = 0x04,      // V_A outside [va_min, 27 V]
        kFaultVbOver = 0x08,       // V_B above vb_max
        kFaultOverPower = 0x10,
        kFaultOverTemp = 0x20,
        kFaultReverse = 0x40,
        kFaultPrecheck = 0x80,      // start-up precheck failed: V_B/V_A outside [ratio min, 0.2], unless V_A <= 13 V and V_B <= V_A * ratio min + 0.25 V (then start from ratio min)
        kFaultDeadTime = 0x100,     // DTxR readback != expected. Permanent: clear_fault does not clear it
        kFaultBadCmd = 0x200,       // ratio/vb_max/va_min not finite, or ratio outside [ratio min, 0.2]
        kFaultBadSample = 0x400,    // non-finite sample, or any ADC average >= 4090 (saturated)
        kFaultStall = 0x800,        // ticks/ADC DMA completions not advancing for 4 ms (IWDG is then not fed)
        kFaultIsrOverrun = 0x1000,  // MREP flag set again at the end of the control ISR
        // ADC1/ADC2 overrun (OVR). With overwrite mode the DMA sequence can slip by one rank and every channel
        // is then read from the wrong slot. Not recoverable in place: IWDG is no longer fed, the MCU resets.
        kFaultAdcOverrun = 0x2000,
    };

    struct Command {
        uint32_t heartbeat;    // host must change this at least every 100 ms (1800 ticks at 18 kHz)
        uint32_t mode;         // Mode
        float ratio;           // target V_B/V_A, must be within [ratio min = 0.0642, 0.2]; otherwise rejected
        float vb_max;          // V_B trip voltage, clamped to <= 26 V
        uint32_t clear_fault;  // write 1 while mode == kOff
        float va_min;          // V_A trip floor, default 10 V, clamped to [8, 27]
        // Outputs enabled while running, OENR bits: 0x1 TA1 (A high, Q1), 0x2 TA2 (A low, Q3),
        // 0x4 TB1 (B high, Q2), 0x8 TB2 (B low, Q4). Must be 1..15, otherwise kFaultBadCmd.
        uint32_t out_mask;
    };

    struct State {
        uint32_t fault;  // latched Fault bits
        uint32_t outputs_on;
        float ratio_now;
        float va_raw;  // before 0.4 V clamp
        float vb_raw;
        float duty_a;
        float duty_b;
        uint32_t hb_age;  // ISR ticks since last heartbeat change
        uint32_t ticks;
        float i_a_fast;   // unfiltered calibrated I_A, used by the 8 A single-tick trip
        float i_b_fast;   // unfiltered calibrated I_B
        uint32_t dtr_a;   // DTxR readback taken by InitDeadTime
        uint32_t dtr_b;
        uint32_t wd_feeds;  // number of IWDG feeds by the task
        uint32_t wd_ready;  // 1 once IWDG runs and both ADC DMA completion counts advanced; 0 forces outputs off
        uint32_t isr_cyc_last;  // DWT cycles of the last control ISR body (72 MHz, bench period 4000 cycles at 18 kHz)
        uint32_t isr_cyc_max;   // max since boot; write 0 over SWD to reset
        uint32_t mrep;          // HRTIM master repetition readback (expect 15 -> 18 kHz control ISR)
        // Snapshot taken by the first Latch() while fault == 0 (cleared together with clear_fault).
        uint32_t snap_fault;  // first fault bit(s)
        uint32_t snap_on;     // outputs_on at that moment
        uint32_t snap_dt;     // ISR ticks since the start request
        float snap_va;        // va_raw / vb_raw / i_a_fast / i_b_fast / filtered i_referee of that tick
        float snap_vb;
        float snap_ia;
        float snap_ib;
        float snap_ir;
        // Peaks since the start request: minimum va_raw and maximum i_b_fast.
        float pk_va_min;
        float pk_ib_max;
        uint32_t adc1_trig;  // timer A CMP2 readback (ADC1 trigger), expect 10500
        uint32_t prev_fault;  // fault word that made the previous boot stop feeding the IWDG (0 = none)
        uint32_t out_mask;    // out_mask latched at the start request
    };

    extern volatile Command g_cmd;
    extern volatile State g_state;

    void InitDeadTime();            // before StartAnalogFrontend (HRTIM counters not started yet)
    void OnControlTick();           // called from HRTIM1_Master_IRQHandler after sampling
    void OnIsrOverrun();            // called at the end of the ISR when MREP is already set again
    const volatile uint16_t* AdcBuffer(unsigned adc);  // raw DMA buffer (24 halfwords), adc 0 = ADC1, 1 = ADC2
    void TaskCheck(uint32_t now_ms);  // default task, every loop: ISR liveness check + IWDG feed
}  // namespace zhurong::bench
