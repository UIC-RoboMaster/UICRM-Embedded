#include "DjiMotorBase.h"
#include "bsp_os.h"
#include "bsp_print.h"
#include "cmsis_os2.h"
#include "dbus.h"
#include "main.h"

namespace {
//constexpr uint16_t FEEDBACK_ID = 0x202;
constexpr float OPEN_ANGLE_DEG = -0.92f;
constexpr float CLOSE_ANGLE_DEG = 2.25f;
constexpr float OPEN_ANGLE = OPEN_ANGLE_DEG * PI / 180.0f;
constexpr float CLOSE_ANGLE = CLOSE_ANGLE_DEG * PI / 180.0f;
constexpr float MAX_SPEED = 2.3f;
constexpr float MAX_CURRENT_RAW = 7000.0f;

bsp::CAN* can2 = nullptr;
driver::Motor3508* lock_motor = nullptr;
controller::DBUS* dbus = nullptr;
}  // namespace

void RM_RTOS_Init() {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);
    print_use_rtt();

    can2 = new bsp::CAN(&hcan2, true);
    lock_motor = new driver::Motor3508(can2, 0X202);
    lock_motor->SetTransmissionRatio(19.0f);

    control::ConstrainedPID::PID_Init_t theta_pid_init = {
        .kp = 125.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = MAX_SPEED,
        .max_iout = 0.0f,
        .deadband = 0.0f,
        .A = 0.0f,
        .B = 0.0f,
        .output_filtering_coefficient = 0.1f,
        .derivative_filtering_coefficient = 0.0f,
        .mode = control::ConstrainedPID::OutputFilter,
    };
    lock_motor->ReInitPID(theta_pid_init, driver::DjiMotorBase::THETA);
    control::ConstrainedPID::PID_Init_t omega_pid_init = {
        .kp = 3000.0f,
        .ki = 2.16f,
        .kd = 0.0f,
        .max_out = MAX_CURRENT_RAW,
            .max_iout = MAX_CURRENT_RAW / 2.0f,
        .deadband = 0.0f,
        .A = 3.0f * PI,
        .B = 2.0f * PI,
        .output_filtering_coefficient = 0.1f,
        .derivative_filtering_coefficient = 0.0f,
        .mode = control::ConstrainedPID::Integral_Limit |
                control::ConstrainedPID::OutputFilter |
                control::ConstrainedPID::Trapezoid_Intergral |
                control::ConstrainedPID::ChangingIntegralRate,
    };
    lock_motor->ReInitPID(omega_pid_init, driver::DjiMotorBase::OMEGA);
    lock_motor->SetMode(driver::DjiMotorBase::THETA | driver::DjiMotorBase::OMEGA);

    dbus = new controller::DBUS(&huart3);
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);
    using enum controller::ThreePositionSwitch;

    uint32_t last_print = 0;
    auto command = Mid;
    while (true) {
        controller::DbusFrame frame{};
        if (dbus->GetState(frame) && dbus->IsOnline()) {
            if (frame.left_switch == Up && command != Up) {
                command = Up;
                lock_motor->SetTarget(OPEN_ANGLE);
            } else if (frame.left_switch == Down && command != Down) {
                command = Down;
                lock_motor->SetTarget(CLOSE_ANGLE);
            }
        }

        if (lock_motor->IsOnline() && command != Mid) {
            lock_motor->Enable();
        } else {
            lock_motor->Disable();
        }

        if (HAL_GetTick() - last_print >= 500) {
            last_print = HAL_GetTick();
            print("motor=%d dbus=%d switch=%d enable=%d output=%d position_deg=%.2f target_deg=%.2f\r\n",
                  lock_motor->IsOnline(),
                  dbus->IsOnline(),
                  static_cast<int>(frame.left_switch),
                  lock_motor->IsEnable(),
                  lock_motor->GetOutput(),
                  lock_motor->GetOutputShaftTheta() * 180.0f / PI,
                  lock_motor->GetTarget() * 180.0f / PI);
        }
        osDelay(5);
    }
}
