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

#pragma once

#include "CanMotorBase.h"
#include "utils.h"

namespace control {

    /**
     * @brief Gimbal V2 configuration data
     * @details Stores the motor offsets, angle limits, and direction settings
     *          used by the gimbal controller.
     */
    /**
     * @brief 云台 V2 配置数据
     * @details 保存云台控制器使用的电机偏移角度、角度限制和方向设置。
     */
    struct gimbal_v2_data_t {
        float pitch_offset_ = 0.0f; /* pitch motor offset angle */
        float yaw_offset_ = 0.0f;   /* yaw motor offset angle   */
        float pitch_max_ = 0.0f;    /* maximum pitch angle     */
        float yaw_max_ = 0.0f;      /* maximum yaw angle       */
        bool pitch_circle_ = false; /* whether pitch can circle */
        bool yaw_circle_ = true;    /* whether yaw can circle  */
        bool pitch_inverted = false;
        bool yaw_inverted = false;
        float pitch_deadband = 0.0f;
        float yaw_deadband = 0.0f;
    };

    /**
     * @brief Gimbal V2 initialization data
     */
    /**
     * @brief 云台 V2 初始化数据
     */
    typedef struct {
        driver::CanMotorBase* pitch_motor; /* pitch motor instance */
        driver::CanMotorBase* yaw_motor;   /* yaw motor instance   */
        gimbal_v2_data_t data;             /* gimbal configuration */
    } gimbal_v2_t;

    /**
     * @brief Modular two-axis gimbal controller
     * @details Keeps pitch and yaw as two independent axes and shares the
     *          common target, limit, deadband, and motor-output logic.
     */
    /**
     * @brief 模块化双轴云台控制器
     * @details 将 pitch 和 yaw 作为两个独立轴，并复用目标、限位、死区和
     *          电机输出逻辑。
     */
    class GimbalV2 {
      public:
        /**
         * @brief Constructor
         * @param gimbal Motors and configuration used to initialize the gimbal
         */
        /**
         * @brief 构造函数
         * @param gimbal 用于初始化云台的电机和配置数据
         */
        explicit GimbalV2(gimbal_v2_t gimbal);

        /**
         * @brief Update the pitch motor output only
         */
        /**
         * @brief 仅更新 pitch 电机输出
         */
        void UpdatePitch();

        /**
         * @brief Update the yaw motor output only
         */
        /**
         * @brief 仅更新 yaw 电机输出
         */
        void UpdateYaw();

        /**
         * @brief Update both motor outputs using motor feedback
         */
        /**
         * @brief 使用电机反馈更新两个电机的输出
         */
        void Update();

        /**
         * @brief Update both motor outputs using IMU feedback
         * @param pitch Pitch angle measured by the IMU, in radians
         * @param yaw Yaw angle measured by the IMU, in radians
         */
        /**
         * @brief 使用 IMU 反馈更新两个电机的输出
         * @param pitch IMU 测量的 pitch 角度，单位为弧度
         * @param yaw IMU 测量的 yaw 角度，单位为弧度
         */
        void UpdateIMU(float pitch, float yaw);

        /**
         * @brief Set an absolute target relative to the calibrated gimbal zero
         * @param target_pitch Absolute pitch target in radians
         * @param target_yaw Absolute yaw target in radians
         */
        /**
         * @brief 设置相对于云台标定零点的绝对目标角度
         * @param target_pitch pitch 目标角度，单位为弧度
         * @param target_yaw yaw 目标角度，单位为弧度
         */
        void TargetAbs(float target_pitch, float target_yaw);

        /**
         * @brief Move the current target by a relative angle
         * @param pitch_delta Relative pitch angle in radians
         * @param yaw_delta Relative yaw angle in radians
         */
        /**
         * @brief 按相对角度移动当前目标
         * @param pitch_delta pitch 相对角度，单位为弧度
         * @param yaw_delta yaw 相对角度，单位为弧度
         */
        void TargetRel(float pitch_delta, float yaw_delta);

        /**
         * @brief Update the gimbal zero offsets
         * @param pitch_offset Pitch offset increment in radians
         * @param yaw_offset Yaw offset increment in radians
         */
        /**
         * @brief 更新云台零点偏移量
         * @param pitch_offset pitch 偏移增量，单位为弧度
         * @param yaw_offset yaw 偏移增量，单位为弧度
         */
        void UpdateOffset(float pitch_offset, float yaw_offset);

        /**
         * @brief Get the current pitch target
         * @return Pitch target including the pitch offset
         */
        /**
         * @brief 获取当前 pitch 目标角度
         * @return 包含 pitch 偏移量的目标角度
         */
        float getPitchTarget() const;

        /**
         * @brief Get the current yaw target
         * @return Yaw target including the yaw offset
         */
        /**
         * @brief 获取当前 yaw 目标角度
         * @return 包含 yaw 偏移量的目标角度
         */
        float getYawTarget() const;

        /**
         * @brief Get the pitch angle measured by the motor encoder
         * @return Pitch angle relative to the configured zero
         */
        /**
         * @brief 获取电机编码器测量的 pitch 角度
         * @return 相对于配置零点的 pitch 角度
         */
        float getPitchByMotor() const;

        /**
         * @brief Get the yaw angle measured by the motor encoder
         * @return Yaw angle relative to the configured zero
         */
        /**
         * @brief 获取电机编码器测量的 yaw 角度
         * @return 相对于配置零点的 yaw 角度
         */
        float getYawByMotor() const;

        /**
         * @brief Get the gimbal configuration
         * @return Pointer to the internal configuration
         */
        /**
         * @brief 获取云台配置数据
         * @return 指向内部配置数据的指针
         */
        const gimbal_v2_data_t* GetData() const;

      private:
        struct Axis {
            driver::CanMotorBase* motor = nullptr;
            float offset = 0.0f;
            float max_angle = 0.0f;
            float target = 0.0f;
            float deadband = 0.0f;
            bool circular = false;
            bool inverted = false;
        };

        Axis pitch_;
        Axis yaw_;
        gimbal_v2_data_t data_;

        static void UpdateAxis(Axis& axis, float feedback_angle, bool use_imu);
        static void SetTarget(Axis& axis, float target);
        static void MoveTarget(Axis& axis, float delta);
        static float LimitTarget(float target, const Axis& axis);
    };

}  // namespace control
