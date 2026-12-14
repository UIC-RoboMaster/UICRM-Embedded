#include "camera_bench.h"

#include <cstring>

#include "DjiMotorBase.h"
#include "DmMotorBase.h"
#include "bsp_os.h"
#include "buzzer_songs.h"
#include "buzzer_task.h"
#include "cmsis_os2.h"
#include "dbus.h"
#include "main.h"
#include "public_port.h"

namespace {
    using namespace camera_bench;
    controller::DBUS* dbus;
    driver::DMMotor4310* pitch;
    class CameraLock final : public driver::Motor3508 {
      public:
        using Motor3508::Motor3508;
        using PID = control::ConstrainedPID;
        using Motor = driver::DjiMotorBase;

        // 在 DJI 电机线程中，PID 算完、发 CAN 前检查本帧的输出。
        void update(bool online, controller::ThreePositionSwitch input, uint32_t now) {
            using enum controller::ThreePositionSwitch;
            if (!online || !IsOnline() || state_.power_on_angle < 0.0f) {
                stop();
                return;
            }
            if (wait_mid_) {
                wait_mid_ = input != Mid;
                previous_ = input;
                return;
            }

            if (starting_ && now - start_ms_ >= LOCK_START_MS) {
                if (std::abs(GetTarget() - GetOutputShaftTheta()) > LOCK_TOLERANCE) {
                    stop();
                    return;
                }
                starting_ = false;
                priming_ = false;
                configure_pid(false);
                SetOutput(std::clamp(GetOutput(), int16_t(-LOCK_HOLD_RAW), LOCK_HOLD_RAW));
            }

            if (priming_) {
                configure_pid(true);
                priming_ = false;
            }

            // 中位保留目标。启动期间拨动可改变方向，但不能延长本轮计时。
            if (input != previous_ && (input == Up || input == Down)) {
                const int endpoint = input == Up ? LOCK_OPEN_RAW : LOCK_CLOSED_RAW;
                const float target = lock_target(endpoint, state_.power_on_angle);
                if (!starting_ || target != GetTarget()) {
                    if (!starting_)
                        start_ms_ = now;
                    SetTarget(target);
                    // ReInitPID 保留上次滤波输出。先用一帧零增益清掉两环历史，避免换向时反推。
                    PID::PID_Init_t zero{};
                    zero.mode = PID::Integral_Limit;
                    ReInitPID(zero, Motor::THETA);
                    ReInitPID(zero, Motor::OMEGA);
                    SetOutput(0);
                    priming_ = true;
                    starting_ = true;
                    Enable();
                }
            }
            previous_ = input;
        }

      private:
        void configure_pid(bool moving) {
            PID::PID_Init_t position{};
            position.kp = moving ? LOCK_POSITION_KP : LOCK_HOLD_POSITION_KP;
            position.max_out = moving ? LOCK_SPEED : LOCK_HOLD_SPEED;
            position.deadband = moving ? 0.0f : LOCK_DEADBAND;
            position.output_filtering_coefficient = 0.1f;
            position.mode = PID::OutputFilter;
            ReInitPID(position, Motor::THETA);

            PID::PID_Init_t velocity{};
            velocity.kp = moving ? LOCK_VELOCITY_KP : LOCK_HOLD_VELOCITY_KP;
            velocity.max_out = moving ? LOCK_START_RAW : LOCK_HOLD_RAW;
            velocity.output_filtering_coefficient = 0.1f;
            // 保持时 max_iout 为零，清除动作阶段的积分。
            velocity.mode = PID::OutputFilter | PID::Integral_Limit;
            if (moving) {
                velocity.ki = LOCK_VELOCITY_KI;
                velocity.max_iout = LOCK_START_RAW / 2.0f;
                velocity.A = 3.0f * PI;
                velocity.B = 2.0f * PI;
                velocity.mode |= PID::Trapezoid_Intergral | PID::ChangingIntegralRate;
            }
            ReInitPID(velocity, Motor::OMEGA);
        }

        void stop() {
            Disable();
            SetOutput(0);
            starting_ = false;
            priming_ = false;
            wait_mid_ = true;
        }

        uint32_t start_ms_ = 0;
        controller::ThreePositionSwitch previous_ = controller::ThreePositionSwitch::Mid;
        bool starting_ = false;
        bool priming_ = false;
        bool wait_mid_ = true;
    };
    CameraLock* lock_motor;

    // DMTool 寄存器号，原始小端值保留给调试器。前 3 项为 uint32，其余为 float。
    // CTRL_MODE, ESC_ID, MST_ID, Gr, PMAX, VMAX, TMAX, KT_Value, GREF, VBus
    constexpr uint8_t pitch_rids[] = {10, 8, 7, 20, 21, 22, 23, 1, 30, 60};
    volatile uint32_t pitch_registers[std::size(pitch_rids)]{};
    volatile uint32_t pitch_valid_mask = 0;

    class BenchPitch final : public driver::DMMotor4310 {
      public:
        explicit BenchPitch(bsp::CAN* bus) : DMMotor4310(bus, PITCH_MASTER_ID, PITCH_ID, driver::DmControlMode::MIT) {
            // 只覆盖本实例。MIT 帧已按输出轴角度映射，不再除以电调内部减速比。
            config_.angle_max = PITCH_PMAX;
            config_.omega_max = PITCH_VMAX;
            config_.torque_max = PITCH_TMAX;
        }

        void UpdateData(const uint8_t data[]) override {
            // 读参回包和位置反馈共用 Master ID，不能让驱动把寄存器值当成角度。
            if (data[0] == (PITCH_ID & 0xff) && data[1] == (PITCH_ID >> 8) && data[2] == 0x33) {
                for (size_t i = 0; i < std::size(pitch_rids); ++i) {
                    if (data[3] != pitch_rids[i])
                        continue;
                    uint32_t raw;
                    std::memcpy(&raw, data + 4, sizeof(raw));
                    pitch_registers[i] = raw;
                    pitch_valid_mask = pitch_valid_mask | (1u << i);
                    break;
                }
                return;
            }
            DMMotor4310::UpdateData(data);
        }
    };

    void read_pitch_config() {
        // 仅在启动阶段、Pitch 失能时读取。每项最多等待 20 ms，不写电调。
        for (size_t i = 0; i < std::size(pitch_rids); ++i) {
            const uint8_t request[8] = {PITCH_ID & 0xff, PITCH_ID >> 8, 0x33, pitch_rids[i]};
            for (int attempt = 0; attempt < 2 && !(pitch_valid_mask & (1u << i)); ++attempt) {
                can2->Transmit(0x7ff, request, sizeof(request));
                osDelay(10);
            }
        }
    }

    // CTRL_MODE 寄存器取值与 CAN 控制帧偏移量不同。运行模式和 Kp 均不保存到电调 Flash。
    constexpr uint32_t POS_VEL_MODE = 2;
    constexpr uint32_t VEL_MODE = 3;
    volatile uint32_t yaw_mode = 0;
    volatile float yaw_pmax = 0.0f;
    volatile float yaw_vmax = 0.0f;
    volatile float yaw_speed_kp = 0.0f;
    volatile float yaw_speed_ki = 0.0f;

    class BenchYaw final : public driver::DMMotor4310 {
      public:
        explicit BenchYaw(bsp::CAN* bus) : DMMotor4310(bus, YAW_MASTER_ID, YAW_ID, driver::DmControlMode::VEL) {
            // SetMode 只负责给板端发送 ID 加一次 0x200。
            SetMode(driver::DmControlMode::VEL);
            Disable();
            SetTarget(0.0f);
        }

        void UpdateData(const uint8_t data[]) override {
            if (data[0] == (YAW_ID & 0xff) && data[1] == (YAW_ID >> 8) && (data[2] == 0x33 || data[2] == 0x55)) {
                // 写入应答不作为模式验证，也不能交给位置解码。
                if (data[2] == 0x33 && data[3] == 10) {
                    uint32_t mode;
                    std::memcpy(&mode, data + 4, sizeof(mode));
                    yaw_mode = mode;
                } else if (data[2] == 0x33) {
                    float value;
                    std::memcpy(&value, data + 4, sizeof(value));
                    switch (data[3]) {
                        case 21:
                            yaw_pmax = value;
                            break;
                        case 22:
                            yaw_vmax = value;
                            break;
                        case 25:
                            yaw_speed_kp = value;
                            break;
                        case 26:
                            yaw_speed_ki = value;
                            break;
                    }
                }
                return;
            }
            DMMotor4310::UpdateData(data);
        }

        bool configure_velocity() {
            // 首次切换时电调仍是 POS_VEL。重启 C 板后电调也可能已经是 VEL。
            const uint8_t disable_pos[8] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfd};
            can1->Transmit(0x100 + YAW_ID, disable_pos, 8);
            osDelay(10);
            Disable();
            osDelay(10);
            const uint8_t read_mode[8] = {YAW_ID, 0, 0x33, 10};
            const uint8_t read_pmax[8] = {YAW_ID, 0, 0x33, 21};
            // 整板冷启动时达妙电调可能晚于 C 板就绪，最多给两秒等有效回包。
            for (int i = 0; i < 100 && (yaw_mode == 0 || yaw_pmax == 0.0f); ++i) {
                can1->Transmit(0x7ff, read_mode, 8);
                osDelay(10);
                can1->Transmit(0x7ff, read_pmax, 8);
                osDelay(10);
            }
            if (!std::isfinite(yaw_pmax) || yaw_pmax <= 0.0f)
                return false;
            config_.angle_max = yaw_pmax;
            if (yaw_mode == POS_VEL_MODE) {
                const uint8_t select_vel[8] = {YAW_ID, 0, 0x55, 10, VEL_MODE};
                yaw_mode = 0;
                can1->Transmit(0x7ff, select_vel, 8);
                osDelay(50);
                for (int i = 0; i < 20 && yaw_mode != VEL_MODE; ++i) {
                    can1->Transmit(0x7ff, read_mode, 8);
                    osDelay(20);
                }
            }
            if (yaw_mode != VEL_MODE)
                return false;

            for (const uint8_t rid : {22, 26}) {
                const uint8_t read[8] = {YAW_ID, 0, 0x33, rid};
                can1->Transmit(0x7ff, read, 8);
                osDelay(10);
            }
            if (std::isfinite(yaw_vmax) && yaw_vmax >= YAW_SPEED)
                config_.omega_max = yaw_vmax;
            return configure_speed_kp();
        }

      private:
        bool read_speed_kp() {
            const uint8_t read_kp[8] = {YAW_ID, 0, 0x33, 25};
            yaw_speed_kp = 0.0f;
            for (int i = 0; i < 5; ++i) {
                can1->Transmit(0x7ff, read_kp, 8);
                osDelay(10);
                if (std::isfinite(yaw_speed_kp) && yaw_speed_kp > 0.0f)
                    return true;
            }
            return false;
        }

        bool configure_speed_kp() {
            // 兼容电调冷启动原值以及上次测试未断电时的值，不写 KI_ASR。
            if (!read_speed_kp())
                return false;
            if (yaw_speed_kp == YAW_SPEED_KP || (yaw_speed_kp != 0.05f && yaw_speed_kp != 0.035f))
                return true;
            uint8_t write_kp[8] = {YAW_ID, 0, 0x55, 25};
            std::memcpy(write_kp + 4, &YAW_SPEED_KP, sizeof(YAW_SPEED_KP));
            can1->Transmit(0x7ff, write_kp, 8);
            osDelay(20);

            return read_speed_kp() && yaw_speed_kp == YAW_SPEED_KP;
        }
    };

    BenchYaw* yaw;

    void init_lock() {
        using Motor = driver::DjiMotorBase;
        static_assert(LOCK_COUNTS == driver::Motor3508Config::MAX_RAW_THETA);
        lock_motor = new CameraLock(can2, LOCK_RX_ID);
        lock_motor->SetTransmissionRatio(LOCK_RATIO);

        lock_motor->SetMode(Motor::THETA | Motor::OMEGA);
        lock_motor->SetTarget(0.0f);
        lock_motor->Disable();
    }

    void home_gimbal(bool yaw_ready) {
        // Pitch 先读绝对角，再接入 MIT 位置增益，避免目标突跳。
        pitch->Enable();
        while (!pitch->IsOnline()) {
            osDelay(1);
        }
        float target = pitch->GetTheta();
        pitch->SetTarget(target);
        pitch->SetMitParams(0.0f, PITCH_KP, PITCH_KD, 0.0f);
        while (target != 0.0f) {
            osDelay(1);
            target = toward_zero(target, HOME_SPEED * 0.001f);
            pitch->SetTarget(target);
        }
        if (yaw_ready) {
            yaw->Enable();
            while (!yaw->IsOnline() || fabsf(yaw->GetTheta()) > YAW_CORRECT_STOP) {
                yaw->SetTarget(yaw->IsOnline() ? home_speed(-yaw->GetTheta()) : 0.0f);
                osDelay(1);
            }
            yaw->SetTarget(0.0f);
        }
    }
}  // namespace

void RM_RTOS_Init() {
    bsp::SetHighresClockTimer(&BOARD_TIM_SYS);
    init_buzzer();
    init_can();
    dbus = new controller::DBUS(&huart3, 100);

    pitch = new BenchPitch(can2);
    pitch->Disable();
    pitch->SetMitParams(0.0f, 0.0f, PITCH_KD, 0.0f);

    yaw = new BenchYaw(can1);
    init_lock();
}

void RM_RTOS_Threads_Init() {
    buzzerTaskHandle = osThreadNew(buzzerTask, nullptr, &buzzerTaskAttribute);
}

void RM_RTOS_Default_Task(const void* args) {
    UNUSED(args);
    Buzzer_Sing(driver::songs::DJI);
    // 与启动音并行等待电调上电，避免只在热复位时能读到寄存器。
    osDelay(1200);
    read_pitch_config();
    const bool yaw_ready = yaw->configure_velocity();
    home_gimbal(yaw_ready);
    driver::DjiMotorBase::RegisterPreOutputCallback(
        [](void*) {
            controller::DbusFrame frame{};
            const bool online = dbus->IsOnline() && dbus->GetState(frame);
            lock_motor->update(online, frame.left_switch, HAL_GetTick());
        },
        nullptr
    );
    float pitch_target = 0.0f;
    YawControl yaw_control;
    uint32_t last_ms = HAL_GetTick();
    while (true) {
        osDelay(1);
        const uint32_t now = HAL_GetTick();
        const float dt = 0.001f * (now - last_ms);
        last_ms = now;

        controller::DbusFrame frame{};
        const bool online = dbus->IsOnline() && dbus->GetState(frame);
        if (yaw_ready) {
            if (online && yaw->IsOnline()) {
                yaw->SetTarget(yaw_control.update(frame.channels[2], yaw->GetTheta(), yaw_pmax, dt));
            } else {
                yaw->SetTarget(0.0f);
                yaw_control = YawControl{.settle_left = YAW_SETTLE_TIME};
            }
        }
        if (!online)
            continue;
        pitch_target = pitch_step(pitch_target, frame.channels[3], dt);
        pitch->SetTarget(pitch_target);
    }
}
