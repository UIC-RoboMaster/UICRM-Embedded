#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace camera_bench {
    constexpr uint16_t PITCH_ID = 0x002;  // CAN2, MIT
    // 实测两台达妙的反馈帧 ID 都是 0，分属不同总线。电机编号在反馈首字节的低四位。
    constexpr uint16_t PITCH_MASTER_ID = 0x000;
    constexpr uint16_t YAW_ID = 0x001;  // CAN1, VEL 控制帧 0x201
    constexpr uint16_t YAW_MASTER_ID = 0x000;
    constexpr uint16_t LOCK_RX_ID = 0x202;  // CAN2, M3508 #2

    constexpr float DEG = 3.14159265f / 180.0f;
    constexpr float PITCH_LIMIT = 20.0f * DEG;
    constexpr float HOME_SPEED = 0.5f;      // rad/s
    constexpr float PITCH_SPEED = 3.5f;     // MIT 目标角变化率，rad/s
    constexpr float YAW_SPEED = 4.0f;       // VEL 满杆速度，rad/s
    constexpr float YAW_SPEED_KP = 0.005f;  // 电调 KP_ASR，原值 0.05，启动时临时设置
    constexpr float YAW_HOME_KP = 4.0f;
    constexpr float YAW_STOP_DECEL = 50.0f;  // rad/s²，满杆松开后约 80 ms 降到零
    constexpr float YAW_SETTLE_TIME = 0.12f;
    constexpr float YAW_HOLD_KP = 2.0f;
    constexpr float YAW_CORRECT_START = 1.25f * DEG;
    constexpr float YAW_CORRECT_STOP = 0.5f * DEG;
    static_assert(YAW_CORRECT_START > YAW_CORRECT_STOP);
    constexpr float PITCH_KP = 15.0f;
    constexpr float PITCH_KD = 2.0f;
    // CAN2 #2 电调寄存器 21～23 的实测值，指令和反馈共用同一组量程。
    constexpr float PITCH_PMAX = 0.9f;   // rad
    constexpr float PITCH_VMAX = 10.0f;  // rad/s
    constexpr float PITCH_TMAX = 28.0f;  // N·m
    static_assert(PITCH_LIMIT <= PITCH_PMAX);
    // 沿用 Thanos 的安装方向，按实机调整正负号。
    constexpr float PITCH_SIGN = -1.0f;
    constexpr float YAW_SIGN = -1.0f;

    // 同一次测量的转子单圈读数，打开 3977/3979，锁紧 5192。当前行程小于半圈。
    constexpr float LOCK_RATIO = 19.0f;
    constexpr int LOCK_COUNTS = 8192;
    constexpr int LOCK_OPEN_RAW = 3978;
    constexpr int LOCK_CLOSED_RAW = 5192;
    // 开、锁动作沿用最初的 m3508_lock 参数，到位后切换到低电流保持。
    constexpr float LOCK_SPEED = 2.3f;  // 输出轴 rad/s
    constexpr float LOCK_POSITION_KP = 125.0f;
    constexpr float LOCK_VELOCITY_KP = 3000.0f;
    constexpr float LOCK_VELOCITY_KI = 2.16f;
    constexpr int16_t LOCK_START_RAW = 7000;
    constexpr int16_t LOCK_HOLD_RAW = 1200;
    constexpr uint32_t LOCK_START_MS = 400;
    constexpr float LOCK_TOLERANCE = 0.12f * DEG;  // 输出轴约 52 格
    constexpr float LOCK_HOLD_SPEED = 0.6f;
    constexpr float LOCK_HOLD_POSITION_KP = 65.0f;
    constexpr float LOCK_HOLD_VELOCITY_KP = 2000.0f;
    constexpr float LOCK_DEADBAND = 0.02f * DEG;
    static_assert(LOCK_CLOSED_RAW > LOCK_OPEN_RAW && LOCK_CLOSED_RAW - LOCK_OPEN_RAW < LOCK_COUNTS / 2);

    // 固定端点换算到 Motor3508 的上电相对角坐标，重启后不会在原位置上继续加行程。
    inline float lock_target(int endpoint, float power_on_angle) {
        constexpr float turn = 360.0f * DEG;
        return std::remainder(endpoint * turn / LOCK_COUNTS - power_on_angle, turn) / LOCK_RATIO;
    }

    inline float toward_zero(float angle, float step) {
        return angle - std::clamp(angle, -step, step);
    }

    inline float pitch_step(float angle, int16_t stick, float dt) {
        return std::clamp(angle + PITCH_SIGN * (stick / 660.0f) * PITCH_SPEED * dt, -PITCH_LIMIT, PITCH_LIMIT);
    }

    inline float home_speed(float error) {
        return std::clamp(YAW_HOME_KP * error, -HOME_SPEED, HOME_SPEED);
    }

    struct YawControl {
        float hold_angle = 0.0f;
        float drive_speed = 0.0f;
        float settle_left = 0.0f;
        bool correcting = false;

        float update(int16_t stick, float angle, float pmax, float dt) {
            // 有杆量时只给速度，不累计绝对位置，跨圈不会折返。
            if (stick != 0) {
                correcting = false;
                settle_left = YAW_SETTLE_TIME;
                drive_speed = YAW_SIGN * (stick / 660.0f) * YAW_SPEED;
                return drive_speed;
            }
            // 松杆先平滑减速，再留一段零速时间，避免反向追赶松杆瞬间的位置。
            if (drive_speed != 0.0f) {
                drive_speed = toward_zero(drive_speed, YAW_STOP_DECEL * dt);
                return drive_speed;
            }
            if (settle_left > 0.0f) {
                hold_angle = angle;
                settle_left -= dt;
                return 0.0f;
            }
            // 双阈值防止编码器微小变化反复触发正反向修正。
            const float error = std::remainder(hold_angle - angle, 2.0f * pmax);
            if (std::abs(error) >= YAW_CORRECT_START)
                correcting = true;
            else if (std::abs(error) <= YAW_CORRECT_STOP)
                correcting = false;
            return correcting ? std::clamp(YAW_HOLD_KP * error, -HOME_SPEED, HOME_SPEED) : 0.0f;
        }
    };
}  // namespace camera_bench
