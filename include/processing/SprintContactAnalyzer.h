#pragma once

#include <cstdint>

#include "processing/ActivityAnalyzer.h"
#include "processing/ContactEnvelopeFilter.h"

namespace vbt::processing
{
    class SprintContactAnalyzer final : public ActivityAnalyzer
    {
    public:
        enum class Phase : uint8_t
        {
            Idle = 0,
            Stance,
            Aerial
        };

        static constexpr uint32_t MAX_TRACKED_STEPS = 128;
        static constexpr uint32_t MIN_VALID_SPRINT_STEPS = 4;

        static constexpr float CONTACT_LPF_CUTOFF_HZ = 12.0f;
        static constexpr uint64_t MAX_LPF_GAP_US = 50000;

        static constexpr float TOUCHDOWN_ONSET_ACCEL_MPS2 = 2.0f;
        static constexpr float AERIAL_TOUCHDOWN_ONSET_RAW_MPS2 = -3.0f;
        static constexpr float AERIAL_TOUCHDOWN_RESET_RAW_MPS2 = -5.0f;
        static constexpr float TOUCHDOWN_IMPACT_ACCEL_MPS2 = 18.0f;
        static constexpr float TOUCHDOWN_CONFIRM_FILT_MPS2 = 6.0f;
        static constexpr float PROPULSION_ACCEL_MPS2 = 3.0f;
        static constexpr float TOEOFF_UNLOAD_FILT_MPS2 = -5.0f;
        static constexpr float TOEOFF_UNLOAD_RAW_MPS2 = -9.0f;
        static constexpr float TOEOFF_ABORT_RAW_MPS2 = -3.0f;
        static constexpr float TOEOFF_REBOUND_DELTA_MPS2 = 2.0f;
        static constexpr float STILL_CALM_ACCEL_MPS2 = 1.2f;       // Calm hold before standing start
        static constexpr float LAUNCH_MOVEMENT_ACCEL_MPS2 = 4.0f;  // First explosive movement out of stillness

        static constexpr uint64_t STILL_HOLD_DURATION_US = 300000;     // 300 ms stillness arms movement trigger
        static constexpr uint64_t MAX_LAUNCH_TO_STEP_US = 2500000;     // Max 2.5 s from launch to first sprint step
        static constexpr uint64_t TOUCHDOWN_WINDOW_US = 90000;   // 90 ms max window from onset to impact confirm
        static constexpr uint64_t TOEOFF_HOLD_US = 16000;        // 16 ms sustained drop below threshold
        static constexpr uint64_t MIN_CONTACT_TIME_US = 70000;   // 70 ms fastest realistic sprint contact
        static constexpr uint64_t MAX_CONTACT_TIME_US = 320000;  // 320 ms max sprint/tempo contact
        static constexpr uint64_t MIN_FLIGHT_TIME_US = 80000;    // 80 ms min aerial time (blocks mid-flight rebound)
        static constexpr uint64_t MAX_FLIGHT_TIME_US = 320000;   // 320 ms max aerial time
        static constexpr uint64_t SPRINT_END_TIMEOUT_US = 600000; // 600 ms with no step ends the sprint bout

        ActivityMode mode() const override { return ActivityMode::SprintContact; }
        bool isEffortInProgress() const override { return phase_ != Phase::Idle; }
        uint8_t phaseCode() const override { return static_cast<uint8_t>(phase_); }

        Phase phase() const { return phase_; }
        uint32_t currentStepCount() const { return stepCount_; }
        const SprintContactMetrics& lastCompletedSprint() const { return lastCompletedSprint_; }

    protected:
        void onReset() override;
        bool onSample(const KinematicSample& sample, bool stationary, ActivityOutput& output) override;
        bool onFinishRecording(ActivityOutput& output) override;

    private:
        void resetCurrentBout();
        void handleIdle(const KinematicSample& sample, float azFilt, bool stationary);
        bool handleStance(float azRaw, float azFilt, uint64_t timestampUs, bool stationary, SprintContactMetrics& output);
        bool handleAerial(float azRaw, float azFilt, uint64_t timestampUs, bool stationary, SprintContactMetrics& output);
        void recordCompletedContact(float contactTimeMs);
        bool finalizeSprintBout(uint64_t timestampUs, SprintContactMetrics& output);

        Phase phase_{Phase::Idle};
        bool sawPropulsion_{false};

        ContactEnvelopeFilter contactFilter_{};

        uint64_t stillStartTimestampUs_{0};
        bool armedFromStill_{false};
        bool startedFromStill_{false};
        uint64_t movementStartTimestampUs_{0};

        uint64_t candidateTouchdownUs_{0};
        bool inToeoffTrough_{false};
        float toeoffTroughMinAz_{0.0f};
        uint64_t toeoffTroughTimestampUs_{0};

        uint32_t stepCount_{0};
        uint32_t flightCount_{0};

        uint64_t sprintStartTimestampUs_{0};
        uint64_t lastStepEventTimestampUs_{0};
        uint64_t touchdownTimestampUs_{0};
        uint64_t toeoffTimestampUs_{0};

        float lastContactTimeMs_{0.0f};
        float contactTimeSumMs_{0.0f};
        float minContactTimeMs_{0.0f};
        float flightTimeSumMs_{0.0f};

        float oddStepContactSumMs_{0.0f};
        uint32_t oddStepCount_{0};
        float evenStepContactSumMs_{0.0f};
        uint32_t evenStepCount_{0};

        float stepContactTimesMs_[MAX_TRACKED_STEPS]{};

        SprintContactMetrics lastCompletedSprint_{};
    };
}
