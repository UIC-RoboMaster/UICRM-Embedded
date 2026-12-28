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

#include "gimbal_v2.h"

#include <cmath>

namespace control {

    GimbalV2::GimbalV2(gimbal_v2_t gimbal) : data_(gimbal.data) {
        pitch_.motor = gimbal.pitch_motor;
        pitch_.offset = data_.pitch_offset_;
        pitch_.max_angle = data_.pitch_max_;
        pitch_.deadband = data_.pitch_deadband;
        pitch_.circular = data_.pitch_circle_;
        pitch_.inverted = data_.pitch_inverted;

        yaw_.motor = gimbal.yaw_motor;
        yaw_.offset = data_.yaw_offset_;
        yaw_.max_angle = data_.yaw_max_;
        yaw_.deadband = data_.yaw_deadband;
        yaw_.circular = data_.yaw_circle_;
        yaw_.inverted = data_.yaw_inverted;
    }

    void GimbalV2::UpdatePitch() {
        UpdateAxis(pitch_, 0.0f, false);
    }

    void GimbalV2::UpdateYaw() {
        UpdateAxis(yaw_, 0.0f, false);
    }

    void GimbalV2::Update() {
        UpdatePitch();
        UpdateYaw();
    }

    void GimbalV2::UpdateIMU(float pitch, float yaw) {
        UpdateAxis(pitch_, pitch, true);
        UpdateAxis(yaw_, yaw, true);
    }

    void GimbalV2::TargetAbs(float target_pitch, float target_yaw) {
        SetTarget(pitch_, target_pitch);
        SetTarget(yaw_, target_yaw);
    }

    void GimbalV2::TargetRel(float pitch_delta, float yaw_delta) {
        MoveTarget(pitch_, pitch_delta);
        MoveTarget(yaw_, yaw_delta);
    }

    void GimbalV2::UpdateOffset(float pitch_offset, float yaw_offset) {
        data_.pitch_offset_ = wrapc<float>(
            data_.pitch_offset_ + pitch_offset,
            0.0f,
            2.0f * PI
        );
        data_.yaw_offset_ = wrapc<float>(
            data_.yaw_offset_ + yaw_offset,
            0.0f,
            2.0f * PI
        );

        pitch_.offset = data_.pitch_offset_;
        yaw_.offset = data_.yaw_offset_;
    }

    float GimbalV2::getPitchTarget() const {
        return pitch_.offset + pitch_.target;
    }

    float GimbalV2::getYawTarget() const {
        return yaw_.offset + yaw_.target;
    }

    float GimbalV2::getPitchByMotor() const {
        return pitch_.motor->GetTheta() - pitch_.offset;
    }

    float GimbalV2::getYawByMotor() const {
        return yaw_.motor->GetTheta() - yaw_.offset;
    }

    const gimbal_v2_data_t* GimbalV2::GetData() const {
        return &data_;
    }

    void GimbalV2::UpdateAxis(
        Axis& axis,
        float feedback_angle,
        bool use_imu
    ) {
        const float current_angle = axis.motor->GetTheta();
        const float target_angle = LimitTarget(axis.target, axis);

        float target_motor_angle = axis.offset + target_angle;
        if (use_imu)
            target_motor_angle -= feedback_angle;

        if (!axis.circular) {
            target_motor_angle = clip<float>(
                target_motor_angle,
                axis.offset - axis.max_angle,
                axis.offset + axis.max_angle
            );
        }

        target_motor_angle = current_angle + wrapc<float>(
            target_motor_angle - current_angle,
            -PI,
            PI
        );

        float error = target_motor_angle - current_angle;
        if (std::fabs(error) <= axis.deadband)
            error = 0.0f;

        axis.motor->SetTarget(current_angle + error);
    }

    void GimbalV2::SetTarget(Axis& axis, float target) {
        if (axis.inverted)
            target = -target;

        axis.target = LimitTarget(target, axis);
    }

    void GimbalV2::MoveTarget(Axis& axis, float delta) {
        if (axis.inverted)
            delta = -delta;

        axis.target = LimitTarget(axis.target + delta, axis);
    }

    float GimbalV2::LimitTarget(float target, const Axis& axis) {
        if (axis.circular)
            return target;

        return clip<float>(target, -axis.max_angle, axis.max_angle);
    }

}  // namespace control
