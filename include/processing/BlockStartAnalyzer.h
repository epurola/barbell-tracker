#pragma once

#include <cstdint>

#include "processing/ActivityAnalyzer.h"
#include "processing/ContactEnvelopeFilter.h"

namespace vbt::processing
{
    class BlockStartAnalyzer final : public ActivityAnalyzer
    {
    public:
        enum class Phase : uint8_t
        {
            Idle = 0,
            SetPosition,
            FirstStepsStance,
            FirstStepsAerial
        };

        static constexpr uint32_t TARGET_BLOCK_STEPS = vbt::BlockStartMetrics::MAX_BLOCK_STEPS;

        static constexpr float CONTACT_LPF_CUTOFF_HZ = 12.0f;
        static constexpr uint64_t MAX_LPF_GAP_US = 50000;

        static constexpr float BLOCK_CLEARANCE_ACCEL_MPS2 = 4.0f;
        static constexpr float BLOCK_DRIVE_CONFIRM_ACCEL_MPS2 = 15.0f;
        static constexpr float STEP_TOUCHDOWN_ONSET_RAW_MPS2 = -3.0f;
        static constexpr float STEP_TOUCHDOWN_RESET_RAW_MPS2 = -5.0f;
        static constexpr float STEP_TOUCHDOWN_ACCEL_MPS2 = 16.0f;
        static constexpr float STEP_TOUCHDOWN_CONFIRM_FILT_MPS2 = 6.0f;
        static constexpr float STEP_TOEOFF_ACCEL_MPS2 = -3.0f;
        static constexpr float SET_CALM_ACCEL_MPS2 = 1.2f;        // Calm hold in loaded SET position
        static constexpr float MIN_VALID_DRIVE_ACCEL_MPS2 = 12.0f; // Real explosive launch guard
        static constexpr float DRIVE_ANGLE_MIN_ACCEL_MPS2 = 2.0f;  // Ignore near-zero samples in drive-angle impulse

        static constexpr uint64_t SET_HOLD_DURATION_US = 300000;  // 300 ms stationary in blocks to lock set position
        static constexpr uint64_t SET_PITCH_WINDOW_US = 120000;   // 120 ms initial burst window for set projection angle
        static constexpr uint64_t TOUCHDOWN_WINDOW_US = 90000;    // 90 ms max window from onset to impact confirm
        static constexpr uint64_t TOEOFF_HOLD_US = 16000;         // 16 ms sustained drop below threshold
        static constexpr uint64_t MIN_BLOCK_PUSH_US = 180000;     // 180 ms min block clearance duration
        static constexpr uint64_t MIN_STEP_CONTACT_US = 70000;    // 70 ms min follow-up contact time
        static constexpr uint64_t MAX_BLOCK_PUSH_US = 650000;     // 650 ms max initial push from dead stop
        static constexpr uint64_t MAX_STEP_CONTACT_US = 350000;   // 350 ms max follow-up step contact
        static constexpr uint64_t MIN_STEP_AERIAL_US = 55000;     // 55 ms min aerial phase
        static constexpr uint64_t MAX_STEP_AERIAL_US = 300000;    // 300 ms max aerial phase

        ActivityMode mode() const override { return ActivityMode::BlockStart; }
        bool isEffortInProgress() const override
        {
            return phase_ == Phase::FirstStepsStance || phase_ == Phase::FirstStepsAerial;
        }
        uint8_t phaseCode() const override { return static_cast<uint8_t>(phase_); }

        Phase phase() const { return phase_; }
        uint32_t capturedSteps() const { return stepCount_; }
        const BlockStartMetrics& lastCompletedStart() const { return lastCompletedStart_; }

    protected:
        void onReset() override;
        bool onSample(const KinematicSample& sample, bool stationary, ActivityOutput& output) override;
        bool onFinishRecording(ActivityOutput& output) override;

    private:
        void resetCurrentStart();
        void resetStepAngleAccumulators();
        void accumulateDriveAngle(const Vector3& linearAccel, float dtSeconds);
        float computeAccumulatedDriveAngleDeg(float vertSum, float horizSum) const;
        void HandleIdle(const KinematicSample& sample, bool stationary);
        void HandleSetPosition(const KinematicSample& sample, bool stationary);
        bool HandleFirstStepsStance(const KinematicSample& sample, float azFilt, float dtSeconds, bool stationary, BlockStartMetrics& output);
        bool HandleFirstStepsAerial(const KinematicSample& sample, float azFilt, bool stationary, BlockStartMetrics& output);
        bool finalizeBlockStart(BlockStartMetrics& output);

        static float horizontalAccelerationMps2(const Vector3& linearAccel);
        static float estimateDriveAngleDeg(const Vector3& linearAccel);

        Phase phase_{Phase::Idle};
        uint32_t stepCount_{0};

        ContactEnvelopeFilter contactFilter_{};

        bool sawBlockDrive_{false};
        uint64_t candidateTouchdownUs_{0};
        uint64_t toeoffHoldStartUs_{0};

        uint64_t stationaryStartTimestampUs_{0};
        uint64_t startTimestampUs_{0};
        uint64_t stepTouchdownTimestampUs_{0};
        uint64_t stepToeoffTimestampUs_{0};

        float setPitchDeg_{0.0f};
        float setVertImpulse_{0.0f};
        float setHorizImpulse_{0.0f};
        float stepVertImpulse_{0.0f};
        float stepHorizImpulse_{0.0f};
        float peakDriveAccelMps2_{0.0f};

        float lastAerialDurationMs_{0.0f};
        float runningContactSumMs_{0.0f};
        uint32_t runningContactCount_{0};
        float aerialTimeSumMs_{0.0f};
        uint32_t aerialCount_{0};

        float stepContactTimesMs_[TARGET_BLOCK_STEPS]{};
        float stepDriveAnglesDeg_[TARGET_BLOCK_STEPS]{};
        float stepStrideRatesHz_[TARGET_BLOCK_STEPS]{};

        BlockStartMetrics lastCompletedStart_{};
    };
}
