#pragma once

#include <cstdint>

#include "processing/ActivityAnalyzer.h"

namespace vbt::processing
{
    class BarbellRepAnalyzer final : public ActivityAnalyzer
    {
    public:
        static constexpr float ECCENTRIC_START_VELOCITY_MPS = -0.10f;
        static constexpr float CONCENTRIC_START_VELOCITY_MPS = 0.08f;
        static constexpr float CONCENTRIC_END_VELOCITY_MPS = 0.0f;
        static constexpr float MIN_RANGE_OF_MOTION_M = 0.10f;
        static constexpr float MIN_COARSE_ECCENTRIC_DROP_M = 0.03f;    // Coarse gate before exact finalizeRep() ROM check
        static constexpr uint64_t MIN_CONCENTRIC_DURATION_US = 150000; // 150 ms
        static constexpr uint64_t MAX_PHASE_DURATION_US = 8000000;     // 8 s timeout
        static constexpr uint64_t MAX_SAMPLE_INTERVAL_US = 50000;      // 50 ms gap reset
        static constexpr float MIN_BARBELL_ACCEL_MPS2 = -9.81f;        // Physical freefall limit (rejects rail chatter)
        static constexpr float MAX_BARBELL_ACCEL_MPS2 = 18.0f;         // Caps extreme top/bottom impact spikes
        static constexpr float CALM_ACCEL_THRESHOLD_MPS2 = 1.2f;       // Loaded bar sway while holding between reps
        static constexpr float CALM_VELOCITY_LEAK_TAU_S = 0.25f;
        static constexpr float ACTIVE_VELOCITY_LEAK_TAU_S = 1.00f;
        static constexpr uint32_t MAX_CYCLE_SAMPLES = 1536;            // ~3 s at 500 Hz (auto-decimates for longer reps)

        ActivityMode mode() const override { return ActivityMode::BarbellVbt; }
        bool isEffortInProgress() const override { return phase_ != RepPhase::Idle; }
        uint8_t phaseCode() const override { return static_cast<uint8_t>(phase_); }

        RepPhase phase() const { return phase_; }
        uint32_t repCount() const { return repCount_; }
        const RepMetrics& lastCompletedRep() const { return lastCompletedRep_; }

    protected:
        void onReset() override;
        bool onSample(const KinematicSample& sample, bool stationary, ActivityOutput& output) override;
        bool onFinishRecording(ActivityOutput& output) override;

    private:
        struct CycleSample
        {
            int16_t azCentiMps2{0}; // Clamped az in 0.01 m/s^2 units
            uint16_t dtUs{0};       // Sample interval in microseconds
        };

        void resetCurrentRep();
        void recordCycleSample(float clampedAz, uint64_t intervalUs);
        void decimateCycleBuffer();
        bool finalizeRep(uint64_t timestampUs, RepMetrics& output);
        bool updateTracker(float clampedAz, float rawAz, uint64_t timestampUs, bool stationary, uint64_t& intervalUsOut);

        void HandleIdle(float vz, float pz, float clampedAz, uint64_t intervalUs, const KinematicSample& sample);
        void HandleEccentric(float pz, float vz, const KinematicSample& sample, bool stationary);
        bool HandleConcentric(float vz, const KinematicSample& sample, bool stationary, RepMetrics& output);

        RepPhase phase_{RepPhase::Idle};
        uint32_t repCount_{0};
        float setMeanVelocitySum_{0.0f};
        RepMetrics lastCompletedRep_{};

        // Drift-free coarse phase tracker (only detects descent / push / top turnaround)
        bool trackerInitialized_{false};
        uint64_t prevTrackerTimestampUs_{0};
        float previousTrackAccelMps2_{0.0f};
        float trackVelocityMps_{0.0f};
        float trackPositionM_{0.0f};

        // Per-rep cycle buffer for exact closed-cycle boundary reconstruction on finalize
        CycleSample cycleSamples_[MAX_CYCLE_SAMPLES]{};
        uint32_t cycleSampleCount_{0};

        uint64_t repStartTimestampUs_{0};
        uint64_t concentricStartTimestampUs_{0};
        float minPositionZ_{0.0f};
        float maxPositionZ_{0.0f};
    };
}
