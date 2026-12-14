#include "camera_bench.h"

#include "DjiMotorBase.h"
#include "bsp_os.h"
#include "cmsis_os2.h"
#include "main.h"
#include "public_port.h"

namespace {
    using namespace camera_bench;
    driver::Motor3508* lock_motor;

    // SWD 读数。角度以第一帧为零，必须在同一次上电内测量两个端点。
    struct Travel {
        uint32_t tick;
        uint32_t feedback_tick;
        float degrees;
        float minimum;
        float maximum;
        float rotor_turns;
        float current;
        int32_t command;
        float raw_encoder;
        float speed;
    };
    volatile Travel travel{};

    void disable_axes() {
        constexpr uint8_t disable[8] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfd};
        can2->Transmit(PITCH_ID, disable, 8);
        can1->Transmit(0x100 + YAW_ID, disable, 8);
        can1->Transmit(0x200 + YAW_ID, disable, 8);
    }
}  // namespace

void RM_RTOS_Init() {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);
    init_can();
    disable_axes();
    lock_motor = new driver::Motor3508(can2, LOCK_RX_ID);
    lock_motor->Disable();
    lock_motor->SetTransmissionRatio(LOCK_RATIO);
    lock_motor->SetMode(driver::DjiMotorBase::CURRENT);
    lock_motor->SetTarget(0.0f);
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);
    while (true) {
        disable_axes();
        if (lock_motor->IsOnline()) {
            const float degrees = lock_motor->GetOutputShaftTheta() / DEG;
            travel.degrees = degrees;
            if (degrees < travel.minimum)
                travel.minimum = degrees;
            if (degrees > travel.maximum)
                travel.maximum = degrees;
            travel.rotor_turns = lock_motor->GetEncoderCumulatedTheta() / (2.0f * PI);
            travel.current = lock_motor->GetTorque() / driver::Motor3508Config::RATED_TORQUE_CONSTANT;
            travel.command = lock_motor->GetOutput();
            travel.raw_encoder = lock_motor->GetTheta() * driver::Motor3508Config::MAX_RAW_THETA / (2.0f * PI);
            travel.speed = lock_motor->GetOutputShaftOmega();
            travel.feedback_tick = lock_motor->GetLastUptime();
        }
        travel.tick = HAL_GetTick();
        osDelay(5);
    }
}
