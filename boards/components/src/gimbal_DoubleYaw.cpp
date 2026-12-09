/*###########################################################
 # Copyright (c) 2026-2027. BNU-HKBU UIC RoboMaster         #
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

#include "gimbal_DoubleYaw.h"

#include <cmath>

#include "DjiMotorBase.h"
#include "utils.h"

namespace control {

    // data_ 必须先于 sign_upper/sign_lower 初始化，方向常量才能读取传入的配置。
    Gimbal_DoubleYaw::Gimbal_DoubleYaw(gimbal_DoubleYaw_t gimbal) : data_(gimbal.data) {
        pitch_motor_ = gimbal.pitch_motor;
        upper_yaw_motor_ = gimbal.upper_yaw_motor;
        lower_yaw_motor_ = gimbal.lower_yaw_motor;

        // 上yaw(小yaw) 是主控轴，upper_yaw_angle_ 保存的是"目标朝向"（电机域），
        // 云台朝向以它为准；下yaw(大yaw)的目标在 Update* 里按协调结果计算
        pitch_target_ = 0.0f;
        upper_yaw_angle_ = data_.upper_yaw_offset_;
        lower_yaw_angle_ = data_.lower_yaw_offset_;

    }

    Gimbal_DoubleYaw::~Gimbal_DoubleYaw() {
    }

    gimbal_DoubleYaw_data_t* Gimbal_DoubleYaw::GetData() {
        return &data_;
    }

    void Gimbal_DoubleYaw::SetYawMode(YawMode mode) {
        if (yaw_mode_ == mode)
            return;
        yaw_mode_ = mode;
        if (mode == YawMode::Assist)
            lower_yaw_angle_ = lower_yaw_motor_->GetOutputShaftCumulatedTheta();
        ResetYawFeedforward();
    }

    Gimbal_DoubleYaw::YawMode Gimbal_DoubleYaw::GetYawMode() const {
        return yaw_mode_;
    }

    void Gimbal_DoubleYaw::Recenter() {
        ResetYawFeedforward();
        TargetAbs(0.0f, 0.0f);
        const float pitch_encoder = pitch_motor_->GetOutputShaftCumulatedTheta();
        pitch_motor_->SetTarget(
            pitch_encoder + wrapc<float>(data_.pitch_offset_ - pitch_encoder, -PI, PI), true);

        // 初始化要求两个关节各自归零，仅让关节角之和归零不能保证到达 offset。
        // offset 和反馈同属编码器域，无需再应用关节方向；选择最近的等价零点。
        const float upper_encoder = upper_yaw_motor_->GetOutputShaftCumulatedTheta();
        const float lower_encoder = lower_yaw_motor_->GetOutputShaftCumulatedTheta();
        upper_yaw_motor_->SetTarget(
            upper_encoder + wrapc<float>(data_.upper_yaw_offset_ - upper_encoder, -PI, PI));
        lower_yaw_angle_ =
            lower_encoder + wrapc<float>(data_.lower_yaw_offset_ - lower_encoder, -PI, PI);
        lower_yaw_motor_->SetTarget(lower_yaw_angle_);
    }

    void Gimbal_DoubleYaw::UpdateEncoder() {
        ResetYawFeedforward();
        // 无 IMU 时，pitch 目标解释为相对标定位置的关节角。
        const float encoder = pitch_motor_->GetOutputShaftCumulatedTheta();
        const float joint = wrapc<float>(encoder - data_.pitch_offset_, -PI, PI);
        const float joint_target = clip<float>(pitch_target_, -data_.pitch_max_, data_.pitch_max_);
        pitch_motor_->SetTarget(encoder + joint_target - joint, true);

        // 没有IMU时，当前朝向取两个yaw电机角度之和
        float current_yaw = getUpperYawByMotor() + getLowerYawByMotor();
        // 目标朝向 = upper_yaw_angle_ - upper_yaw_offset_
        float target_yaw = upper_yaw_angle_ - data_.upper_yaw_offset_;
        CoordinateYaw(wrapc<float>(target_yaw - current_yaw, -PI, PI));
    }

    void Gimbal_DoubleYaw::UpdateIMU(float imu_pitch_angle, float imu_yaw_angle) {
        // IMU 随 pitch 转动，调用方将其正方向统一为编码器增大的方向。
        // 姿态目标以水平为零；只有编码器反馈需要消除整圈偏置。
        const float encoder = pitch_motor_->GetOutputShaftCumulatedTheta();
        const float joint = wrapc<float>(encoder - data_.pitch_offset_, -PI, PI);
        const float pitch_error = pitch_target_ - imu_pitch_angle;
        const float joint_target = clip<float>(
            joint + pitch_error, -data_.pitch_max_, data_.pitch_max_);
        float delta = joint_target - joint;

        // 已越界时仍允许拉回，不能用死区把关节保持在限位外。
        const bool within_limits = joint >= -data_.pitch_max_ && joint <= data_.pitch_max_;
        if (within_limits && abs(delta) < data_.pitch_deadband)
            delta = 0.0f;

        pitch_motor_->SetTarget(encoder + delta, true);
        // 机械饱和不改写 pitch_target_ 或 offset，可达后继续追踪原姿态目标。

        // ===== 大小yaw =====
        // IMU 装在云台(上yaw输出)上，imu_yaw 就是云台相对地面的朝向；
        // 目标朝向 = upper_yaw_angle_ - upper_yaw_offset_。
        // imu_yaw 与目标只差若干个 2π，所以不需要先折算到 [0, 2π]
        float yaw_diff = wrapc<float>(upper_yaw_angle_ - data_.upper_yaw_offset_ - imu_yaw_angle, -PI, PI);
        CoordinateYaw(yaw_diff);
    }

    float Gimbal_DoubleYaw::LimitFeedforward(float feedforward, float angle, float target, bool continuous, float limit) {
        if (continuous)
            return feedforward;
        if (limit <= 0)
            return 0;
        // Position targets are already clamped by CoordinateYaw. Do not add
        // an outward velocity when either the joint or its target is at a stop.
        constexpr float epsilon = 0.0001f;
        if (feedforward > 0 && (angle >= limit - epsilon || target >= limit - epsilon))
            return 0;
        if (feedforward < 0 && (angle <= -limit + epsilon || target <= -limit + epsilon))
            return 0;
        return feedforward;
    }

    void Gimbal_DoubleYaw::UpdateYawFeedforward(float chassis_yaw_rate, bool chassis_valid) {
        if (!chassis_valid)
            chassis_yaw_rate = 0;

        // 未使能的下 yaw 也可能被带动，仍需补偿其实际运动。
        const float lower_rate = sign_lower * lower_yaw_motor_->GetOutputShaftOmega();
        float lower_feedforward = 0, upper_feedforward = 0;

        if (yaw_mode_ == YawMode::Follow && lower_yaw_motor_->IsEnable()) {
            const float encoder = lower_yaw_motor_->GetOutputShaftCumulatedTheta();
            float angle = sign_lower * (encoder - data_.lower_yaw_offset_);

            // 有限行程使用最近的机械零点，与 getLowerYawByMotor 保持一致。
            if (!data_.lower_yaw_circle_)
                angle = wrapc<float>(angle, -PI, PI);

            const float target = angle + sign_lower * std::remainder(lower_yaw_motor_->GetTarget() - encoder, 2 * PI);
            lower_feedforward = sign_lower * LimitFeedforward(
                -chassis_yaw_rate, angle, target, data_.lower_yaw_circle_, data_.lower_yaw_max_);
        }
        if (upper_yaw_motor_->IsEnable()) {
            const float encoder = upper_yaw_motor_->GetOutputShaftCumulatedTheta();
            const float angle = std::remainder(sign_upper * (encoder - data_.upper_yaw_offset_), 2 * PI);
            const float target = angle + sign_upper * std::remainder(upper_yaw_motor_->GetTarget() - encoder, 2 * PI);

            upper_feedforward = sign_upper * LimitFeedforward(
                -(chassis_yaw_rate + lower_rate), angle, target, data_.upper_yaw_circle_, data_.upper_yaw_max_);
        }

        lower_yaw_motor_->SetSpeedFeedforward(lower_feedforward);
        upper_yaw_motor_->SetSpeedFeedforward(upper_feedforward);
    }

    void Gimbal_DoubleYaw::ResetYawFeedforward() {
        upper_yaw_motor_->SetSpeedFeedforward(0);
        lower_yaw_motor_->SetSpeedFeedforward(0);
    }

    void Gimbal_DoubleYaw::CoordinateYaw(float yaw_diff) {
        const float u = getUpperYawByMotor();
        const float l = getLowerYawByMotor();
        const float upper_encoder = upper_yaw_motor_->GetOutputShaftCumulatedTheta();
        const float lower_encoder = lower_yaw_motor_->GetOutputShaftCumulatedTheta();

        // 分配使用未经过上 yaw 死区/限幅的目标，越界需求不能被死区吞掉。
        const float upper_demand = u + yaw_diff;

        // 上yaw快速瞄准，只补偿下yaw已经实际完成的运动，不提前让角。
        if (abs(yaw_diff) < data_.upper_yaw_deadband)
            yaw_diff = 0.0f;
        float upper_target = u + yaw_diff;
        if (!data_.upper_yaw_circle_)
            upper_target = clip<float>(upper_target, -data_.upper_yaw_max_, data_.upper_yaw_max_);
        upper_yaw_motor_->SetTarget(upper_encoder + sign_upper * (upper_target - u));

        if (yaw_mode_ == YawMode::Assist) {
            // 以保存的大 yaw 目标为基准分配，避免每周期把反馈漂移写入保持目标。
            // 扣除尚未完成的大 yaw 位移，避免反复累加同一份超限需求。
            float lower_delta = sign_lower * (lower_yaw_angle_ - lower_encoder);
            if (!data_.upper_yaw_circle_) {
                // 1/2 行程仅用于分配：上 yaw 仍可使用完整机械行程快速瞄准，
                // 随下 yaw 的实际运动回到该范围边界，不强制回零。
                const float assist_limit = data_.upper_yaw_max_ / 2.0f;
                const float upper_at_hold = upper_demand - lower_delta;
                lower_delta += upper_at_hold -
                    clip<float>(upper_at_hold, -assist_limit, assist_limit);
            }
            if (!data_.lower_yaw_circle_)
                lower_delta = clip<float>(l + lower_delta, -data_.lower_yaw_max_, data_.lower_yaw_max_) - l;

            lower_yaw_angle_ = lower_encoder + sign_lower * lower_delta;
            lower_yaw_motor_->SetTarget(lower_yaw_angle_);
            // 即使调用方本周期不更新前馈，也不能残留大 yaw 的底盘补偿。
            lower_yaw_motor_->SetSpeedFeedforward(0);
            return;
        }

        // 实时跟随保留原有分配及死区：下 yaw 同周期响应完整接手需求。
        float lower_delta = wrapc<float>(upper_demand, -PI, PI);
        if (!data_.lower_yaw_circle_) {
            const float lower_target = clip<float>(l + lower_delta, -data_.lower_yaw_max_, data_.lower_yaw_max_);
            lower_delta = lower_target - l;
        }
        // 死区作用于完整接手误差；每周期明确下发保持/跟随目标。
        if (abs(lower_delta) < data_.lower_yaw_deadband)
            lower_delta = 0.0f;
        lower_yaw_angle_ = lower_encoder + sign_lower * lower_delta;
        lower_yaw_motor_->SetTarget(lower_yaw_angle_);
    }

    void Gimbal_DoubleYaw::TargetAbs(float abs_pitch, float abs_yaw) {
        if (data_.pitch_inverted)
            abs_pitch = -abs_pitch;
        pitch_target_ = clip<float>(abs_pitch, -data_.pitch_max_, data_.pitch_max_);

        // 目标朝向不受 upper_yaw_max_ 限幅：±90° 是上yaw关节相对下yaw的行程，
        // 只要大小yaw协调，云台相对车身/地面可以指向任意角度
        upper_yaw_angle_ = wrapc<float>(abs_yaw + data_.upper_yaw_offset_, 0, 2 * PI);
    }

    void Gimbal_DoubleYaw::TargetRel(float rel_pitch, float rel_yaw) {
        if (data_.pitch_inverted)
            rel_pitch = -rel_pitch;
        // 保存饱和后的目标，持续同向输入不会绕圈，反向输入立即生效。
        pitch_target_ = clip<float>(pitch_target_ + rel_pitch, -data_.pitch_max_, data_.pitch_max_);
        // 相对量叠加在"目标朝向"上，具体怎么分给两个yaw由 Update* 里的协调逻辑决定
        upper_yaw_angle_ = wrapc<float>(upper_yaw_angle_ + rel_yaw, 0, 2 * PI);
    }

    void Gimbal_DoubleYaw::SetPitchOffset(float encoder_at_level) {
        data_.pitch_offset_ = wrapc<float>(encoder_at_level, 0, 2 * PI);
    }

    void Gimbal_DoubleYaw::UpdateOffset(float pitch_offset_delta, float upper_yaw_offset, float lower_yaw_offset) {
        // pitch 目标独立于 offset；yaw 目标仍包含 offset，更新时保持其相对值。
        float upper_yaw_relative = upper_yaw_angle_ - data_.upper_yaw_offset_;

        SetPitchOffset(data_.pitch_offset_ + pitch_offset_delta);
        data_.upper_yaw_offset_ = wrap<float>(upper_yaw_offset + data_.upper_yaw_offset_, 0, 2 * PI);
        data_.lower_yaw_offset_ = wrap<float>(lower_yaw_offset + data_.lower_yaw_offset_, 0, 2 * PI);

        upper_yaw_angle_ = wrapc<float>(upper_yaw_relative + data_.upper_yaw_offset_, 0, 2 * PI);
    }

    float Gimbal_DoubleYaw::getPitchTarget() const {
        return pitch_target_;
    }

    float Gimbal_DoubleYaw::getUpperYawTarget() const {
        return upper_yaw_angle_;
    }

    float Gimbal_DoubleYaw::getLowerYawTarget() const {
        return lower_yaw_angle_;
    }

    float Gimbal_DoubleYaw::getPitchByMotor() const {
        return wrapc<float>(pitch_motor_->GetOutputShaftCumulatedTheta() - data_.pitch_offset_, -PI, PI);
    }

    float Gimbal_DoubleYaw::getUpperYawByMotor() const {
        // 上yaw编码器测的是它相对下yaw(定子)的角度，减去标定中心就是关节角。
        // 机械行程为 ±90°，但累计反馈可能带有整圈偏置；先消除任意整圈偏置，
        // 再由 CoordinateYaw 对相对 offset 的关节目标限幅。
        float angle = upper_yaw_motor_->GetOutputShaftCumulatedTheta() - data_.upper_yaw_offset_;
        if (data_.upper_yaw_inverted)
            angle = -angle;
        return wrapc<float>(angle, -PI, PI);
    }

    float Gimbal_DoubleYaw::getLowerYawByMotor() const {
        float angle = lower_yaw_motor_->GetOutputShaftCumulatedTheta() - data_.lower_yaw_offset_;
        if (data_.lower_yaw_inverted)
            angle = -angle;
        // 有限行程以最近的机械中心为零，去掉累计反馈中的整圈偏置；连续旋转保留圈数。
        if (!data_.lower_yaw_circle_)
            angle = wrapc<float>(angle, -PI, PI);
        return angle;
    }
}  // namespace control
