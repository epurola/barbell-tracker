#pragma once
#include <cstdint>
#include "contracts/ImuTypes.h"
#include "contracts/OrientationTypes.h"

namespace vbt::processing
{
    class OrientationEstimator
    {
        public:
            static constexpr float GRAVITY_MPS2 = 9.80665f;
            static constexpr float MIN_CORRECTION_GRAVITY_MPS2 = GRAVITY_MPS2 * 0.92f;
            static constexpr float MAX_CORRECTION_GRAVITY_MPS2 = GRAVITY_MPS2 * 1.08f;
            static constexpr float MAX_CORRECTION_GYRO_RADPS = 0.8f;
            static constexpr uint32_t CALM_HOLD_SAMPLES = 25; // 50 ms continuous calm at 500 Hz
            static constexpr float ACCEL_CORRECTION_GAIN = 1.5f;
            static constexpr float SPRINT_RUNNING_ACCEL_GAIN = 0.12f;
            static constexpr float GYRO_BIAS_INTEGRAL_GAIN = 0.03f;
            static constexpr float MAX_GYRO_BIAS_INTEGRAL_RADPS = 0.15f;
            static constexpr float MIN_REINIT_GRAVITY_MPS2 = GRAVITY_MPS2 * 0.85f;
            static constexpr float MAX_REINIT_GRAVITY_MPS2 = GRAVITY_MPS2 * 1.15f;
            static constexpr float MAX_REINIT_GYRO_RADPS = 1.5f;
            static constexpr float MAX_RUNNING_ACCEL_G = 4.0f;
            static constexpr uint64_t MAX_SAMPLE_INTERVAL_US = 50000;

        bool update(const FilteredImuSample& input, OrientationState& output);
        void reset();
        void setRunningAccelGain(float gain)
        {
            runningAccelGain_ = (gain > 0.0f && gain <= 0.5f) ? gain : 0.0f;
        }
        float runningAccelGain() const { return runningAccelGain_; }
        bool initialized() const { return initialized_; }
        const Quaternion& orientation() const { return orientation_; }

        private:
            bool initialized_{false};
            uint64_t previousTimestampUs_{0};
            uint32_t calmHoldSamples_{0};
            float runningAccelGain_{0.0f};
            Quaternion orientation_{};
            Vector3 gyroBiasIntegralRadps_{};
            static Quaternion initializeFromGravity(const Vector3& accelerationMps2);
            static Quaternion normalize(const Quaternion& q);
            static Vector3 expectedGravityBody(const Quaternion& bodyToWorld);
    };
}