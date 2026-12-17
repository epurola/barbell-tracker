#include "processing/StandingJumpAnalyzer.h"

#include <cmath>

namespace vbt::processing
{
    void StandingJumpAnalyzer::onReset()
    {
        resetCurrentJump();
        landingCooldownUntilUs_ = 0;
        jumpCount_ = 0;
        jumpHeightSumCm_ = 0.0f;
        lastCompletedJump_ = {};
    }

    void StandingJumpAnalyzer::resetCurrentJump()
    {
        phase_ = Phase::Idle;
        takeoffTimestampUs_ = 0;
        propulsionStartTimestampUs_ = 0;
        lastFlightTimestampUs_ = 0;
        freefallDurationUs_ = 0;
        minPropulsionVelocityMps_ = 0.0f;
        peakPropulsionDeltaVMps_ = 0.0f;
        peakPropulsionAccelMps2_ = 0.0f;
        peakVelocityMps_ = 0.0f;
        takeoffVelocityMps_ = 0.0f;
    }

    bool StandingJumpAnalyzer::onFinishRecording(ActivityOutput& output)
    {
        resetCurrentJump();
        if (jumpCount_ > 0)
        {
            output.jump = lastCompletedJump_;
            return true;
        }
        return false;
    }

    bool StandingJumpAnalyzer::onSample(const KinematicSample& sample, bool stationary, ActivityOutput& output)
    {
        const float vz = sample.velocity_mps.z;
        const float az = sample.linear_acceleration_mps2.z;

        switch (phase_)
        {
            case Phase::Idle:
                HandleIdle(vz, az, sample.timestamp_us, stationary);
                break;

            case Phase::Propulsion:
                HandlePropulsion(vz, az, sample.timestamp_us, stationary);
                break;

            case Phase::Flight:
                return HandleFlight(az, sample.timestamp_us, output.jump);

            default:
                resetCurrentJump();
                break;
        }

        output.jump = lastCompletedJump_;
        return false;
    }

    void StandingJumpAnalyzer::HandleIdle(float vz, float az, uint64_t timestampUs, bool stationary)
    {
        if (stationary || timestampUs < landingCooldownUntilUs_)
        {
            return;
        }

        // Trigger propulsion on acceleration (dip unweighting or upward push) so velocity
        // drift during loaded sway or back-to-back jumps cannot block or falsely start a jump.
        if (az >= PUSH_START_ACCEL_MPS2 || az <= DIP_START_ACCEL_MPS2)
        {
            phase_ = Phase::Propulsion;
            propulsionStartTimestampUs_ = timestampUs;
            minPropulsionVelocityMps_ = vz;
            peakPropulsionDeltaVMps_ = 0.0f;
            peakPropulsionAccelMps2_ = az;
            peakVelocityMps_ = vz > 0.0f ? vz : 0.0f;
            takeoffVelocityMps_ = 0.0f;
        }
    }

    void StandingJumpAnalyzer::HandlePropulsion(float vz, float az, uint64_t timestampUs, bool stationary)
    {
        if (timestampUs - propulsionStartTimestampUs_ > MAX_PROPULSION_DURATION_US)
        {
            resetCurrentJump();
            return;
        }

        if (stationary)
        {
            resetCurrentJump();
            return;
        }

        if (vz < minPropulsionVelocityMps_) minPropulsionVelocityMps_ = vz;
        const float deltaV = vz - minPropulsionVelocityMps_;
        if (deltaV > peakPropulsionDeltaVMps_) peakPropulsionDeltaVMps_ = deltaV;
        if (az > peakPropulsionAccelMps2_) peakPropulsionAccelMps2_ = az;
        if (vz > peakVelocityMps_) peakVelocityMps_ = vz;

        if (az <= TAKEOFF_FREEFALL_ACCEL_MPS2 &&
            peakPropulsionDeltaVMps_ >= MIN_TAKEOFF_VELOCITY_MPS &&
            peakPropulsionAccelMps2_ >= PUSH_START_ACCEL_MPS2)
        {
            phase_ = Phase::Flight;
            takeoffTimestampUs_ = timestampUs;
            lastFlightTimestampUs_ = timestampUs;
            freefallDurationUs_ = 0;
            takeoffVelocityMps_ = vz > 0.0f ? vz : peakVelocityMps_;
        }
    }

    bool StandingJumpAnalyzer::HandleFlight(float az, uint64_t timestampUs, JumpMetrics& output)
    {
        if (timestampUs <= takeoffTimestampUs_) return false;

        if (timestampUs > lastFlightTimestampUs_)
        {
            if (az <= FLIGHT_FREEFALL_ACCEL_MPS2)
            {
                freefallDurationUs_ += (timestampUs - lastFlightTimestampUs_);
            }
            lastFlightTimestampUs_ = timestampUs;
        }

        const uint64_t flightDurationUs = timestampUs - takeoffTimestampUs_;

        if (flightDurationUs > MAX_FLIGHT_TIME_US)
        {
            resetCurrentJump();
            return false;
        }

        if (flightDurationUs < MIN_FLIGHT_TIME_US) return false;

        if (az >= LANDING_IMPACT_ACCEL_MPS2)
        {
            const float freefallFraction = static_cast<float>(freefallDurationUs_) / static_cast<float>(flightDurationUs);
            if (freefallFraction < MIN_FREEFALL_FRACTION)
            {
                resetCurrentJump();
                return false;
            }

            const float flightTimeMs = static_cast<float>(flightDurationUs) / 1000.0f;
            const float flightTimeSeconds = static_cast<float>(flightDurationUs) / 1000000.0f;
            const float jumpHeightCm = 100.0f * 0.125f * GRAVITY_MPS2 * flightTimeSeconds * flightTimeSeconds;
            const float flightTakeoffVelocityMps = 0.5f * GRAVITY_MPS2 * flightTimeSeconds;
            const float reportedPeakVelocityMps = (peakVelocityMps_ > flightTakeoffVelocityMps) ? peakVelocityMps_ : flightTakeoffVelocityMps;

            const uint32_t jumpIndex = jumpCount_;
            ++jumpCount_;
            jumpHeightSumCm_ += jumpHeightCm;

            JumpMetrics completed = lastCompletedJump_;
            completed.jump_number = jumpCount_;
            completed.takeoff_timestamp_us = takeoffTimestampUs_;
            completed.landing_timestamp_us = timestampUs;
            completed.flight_time_ms = flightTimeMs;
            completed.takeoff_velocity_mps = flightTakeoffVelocityMps;
            completed.peak_velocity_mps = reportedPeakVelocityMps;
            completed.jump_height_cm = jumpHeightCm;

            if (jumpIndex < JumpMetrics::MAX_SET_JUMPS)
            {
                completed.jump_heights_cm[jumpIndex] = jumpHeightCm;
            }

            if (jumpHeightCm > completed.best_jump_height_cm)
            {
                completed.best_jump_height_cm = jumpHeightCm;
            }

            completed.mean_jump_height_cm = jumpHeightSumCm_ / static_cast<float>(jumpCount_);
            completed.valid = true;

            lastCompletedJump_ = completed;
            output = completed;

            resetCurrentJump();
            landingCooldownUntilUs_ = timestampUs + LANDING_COOLDOWN_US;
            return true;
        }
        return false;
    }
}
