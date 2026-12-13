#include "processing/BlockStartAnalyzer.h"

#include <cmath>

namespace vbt::processing
{
    float BlockStartAnalyzer::horizontalAccelerationMps2(const Vector3& linearAccel)
    {
        return std::sqrt(linearAccel.x * linearAccel.x + linearAccel.y * linearAccel.y);
    }

    float BlockStartAnalyzer::estimateDriveAngleDeg(const Vector3& linearAccel)
    {
        // Angle of total drive vector above the horizontal track (0 deg = horizontal, 90 deg = vertical)
        constexpr float RAD_TO_DEG = 57.2957795f;
        const float horiz = horizontalAccelerationMps2(linearAccel);
        const float vert = linearAccel.z > 0.0f ? linearAccel.z : 0.0f;
        return std::atan2(vert, horiz > 0.001f ? horiz : 0.001f) * RAD_TO_DEG;
    }

    void BlockStartAnalyzer::onReset()
    {
        resetCurrentStart();
        contactFilter_.reset();
        lastCompletedStart_ = {};
    }

    void BlockStartAnalyzer::resetCurrentStart()
    {
        phase_ = Phase::Idle;
        stepCount_ = 0;
        sawBlockDrive_ = false;
        candidateTouchdownUs_ = 0;
        toeoffHoldStartUs_ = 0;
        stationaryStartTimestampUs_ = 0;
        startTimestampUs_ = 0;
        stepTouchdownTimestampUs_ = 0;
        stepToeoffTimestampUs_ = 0;
        setPitchDeg_ = 0.0f;
        setVertImpulse_ = 0.0f;
        setHorizImpulse_ = 0.0f;
        stepVertImpulse_ = 0.0f;
        stepHorizImpulse_ = 0.0f;
        peakDriveAccelMps2_ = 0.0f;
        lastAerialDurationMs_ = 0.0f;
        runningContactSumMs_ = 0.0f;
        runningContactCount_ = 0;
        aerialTimeSumMs_ = 0.0f;
        aerialCount_ = 0;
        for (uint32_t i = 0; i < TARGET_BLOCK_STEPS; ++i)
        {
            stepContactTimesMs_[i] = 0.0f;
            stepDriveAnglesDeg_[i] = 0.0f;
            stepStrideRatesHz_[i] = 0.0f;
        }
    }

    void BlockStartAnalyzer::resetStepAngleAccumulators()
    {
        stepVertImpulse_ = 0.0f;
        stepHorizImpulse_ = 0.0f;
    }

    void BlockStartAnalyzer::accumulateDriveAngle(const Vector3& linearAccel, float dtSeconds)
    {
        if (dtSeconds <= 0.0f) return;
        const float total = linearAccel.magnitude();
        if (total < DRIVE_ANGLE_MIN_ACCEL_MPS2) return;

        const float horiz = horizontalAccelerationMps2(linearAccel);
        const float vert = linearAccel.z > 0.0f ? linearAccel.z : 0.0f;
        stepVertImpulse_ += vert * dtSeconds;
        stepHorizImpulse_ += horiz * dtSeconds;
    }

    float BlockStartAnalyzer::computeAccumulatedDriveAngleDeg(float vertSum, float horizSum) const
    {
        constexpr float RAD_TO_DEG = 57.2957795f;
        if (vertSum <= 0.0001f && horizSum <= 0.0001f) return 0.0f;
        return std::atan2(vertSum, horizSum > 0.0001f ? horizSum : 0.0001f) * RAD_TO_DEG;
    }

    bool BlockStartAnalyzer::onFinishRecording(ActivityOutput& output)
    {
        if (stepCount_ > 0 || startTimestampUs_ != 0)
        {
            return finalizeBlockStart(output.block_start);
        }
        resetCurrentStart();
        if (lastCompletedStart_.valid)
        {
            output.block_start = lastCompletedStart_;
            return true;
        }
        return false;
    }

    bool BlockStartAnalyzer::onSample(const KinematicSample& sample, bool stationary, ActivityOutput& output)
    {
        const float dtSeconds = contactFilter_.dtSecondsSincePrevious(sample.timestamp_us, MAX_LPF_GAP_US);
        const float azFilt = contactFilter_.update(sample.linear_acceleration_mps2.z, sample.timestamp_us, CONTACT_LPF_CUTOFF_HZ, MAX_LPF_GAP_US);

        switch (phase_)
        {
            case Phase::Idle:
                HandleIdle(sample, stationary);
                break;
            case Phase::SetPosition:
                HandleSetPosition(sample, stationary);
                break;
            case Phase::FirstStepsStance:
                if (HandleFirstStepsStance(sample, azFilt, dtSeconds, stationary, output.block_start)) return true;
                break;
            case Phase::FirstStepsAerial:
                if (HandleFirstStepsAerial(sample, azFilt, stationary, output.block_start)) return true;
                break;
            default:
                resetCurrentStart();
                break;
        }
        output.block_start = lastCompletedStart_;
        return false;
    }

    void BlockStartAnalyzer::HandleIdle(const KinematicSample& sample, bool stationary)
    {
        // One block start per recording session so walking back after the finish line
        // never overwrites the real start timestamp or first-8-step metrics.
        if (lastCompletedStart_.valid) return;

        const bool calmInSet = stationary || (sample.linear_acceleration_mps2.magnitude() <= SET_CALM_ACCEL_MPS2);
        if (!calmInSet)
        {
            stationaryStartTimestampUs_ = 0;
            return;
        }

        if (stationaryStartTimestampUs_ == 0)
        {
            stationaryStartTimestampUs_ = sample.timestamp_us;
        }

        if ((sample.timestamp_us - stationaryStartTimestampUs_) >= SET_HOLD_DURATION_US)
        {
            phase_ = Phase::SetPosition;
        }
    }

    void BlockStartAnalyzer::HandleSetPosition(const KinematicSample& sample, bool stationary)
    {
        if (stationary) return;

        const float totalDriveAccel = sample.linear_acceleration_mps2.magnitude();
        if (totalDriveAccel >= BLOCK_CLEARANCE_ACCEL_MPS2)
        {
            phase_ = Phase::FirstStepsStance;
            startTimestampUs_ = sample.timestamp_us;
            stepTouchdownTimestampUs_ = sample.timestamp_us;
            peakDriveAccelMps2_ = totalDriveAccel;
            sawBlockDrive_ = (sample.linear_acceleration_mps2.z >= BLOCK_DRIVE_CONFIRM_ACCEL_MPS2) ||
                             (totalDriveAccel >= BLOCK_DRIVE_CONFIRM_ACCEL_MPS2);
            candidateTouchdownUs_ = 0;
            toeoffHoldStartUs_ = 0;
            resetStepAngleAccumulators();
            setVertImpulse_ = 0.0f;
            setHorizImpulse_ = 0.0f;
            setPitchDeg_ = estimateDriveAngleDeg(sample.linear_acceleration_mps2);
        }
    }

    bool BlockStartAnalyzer::HandleFirstStepsStance(const KinematicSample& sample, float azFilt, float dtSeconds, bool stationary, BlockStartMetrics& output)
    {
        const uint64_t contactDurationUs = (sample.timestamp_us >= stepTouchdownTimestampUs_)
            ? (sample.timestamp_us - stepTouchdownTimestampUs_)
            : 0;
        const uint64_t maxContactUs = (stepCount_ == 0) ? MAX_BLOCK_PUSH_US : MAX_STEP_CONTACT_US;
        if (stationary || contactDurationUs > maxContactUs)
        {
            return finalizeBlockStart(output);
        }

        const float totalDriveAccel = sample.linear_acceleration_mps2.magnitude();
        if (totalDriveAccel > peakDriveAccelMps2_)
        {
            peakDriveAccelMps2_ = totalDriveAccel;
        }

        if (stepCount_ == 0)
        {
            if (sample.linear_acceleration_mps2.z >= BLOCK_DRIVE_CONFIRM_ACCEL_MPS2 ||
                totalDriveAccel >= BLOCK_DRIVE_CONFIRM_ACCEL_MPS2)
            {
                sawBlockDrive_ = true;
            }
            if (contactDurationUs <= SET_PITCH_WINDOW_US && totalDriveAccel >= DRIVE_ANGLE_MIN_ACCEL_MPS2)
            {
                const float horiz = horizontalAccelerationMps2(sample.linear_acceleration_mps2);
                const float vert = sample.linear_acceleration_mps2.z > 0.0f ? sample.linear_acceleration_mps2.z : 0.0f;
                setVertImpulse_ += vert * dtSeconds;
                setHorizImpulse_ += horiz * dtSeconds;
                setPitchDeg_ = computeAccumulatedDriveAngleDeg(setVertImpulse_, setHorizImpulse_);
            }
        }

        accumulateDriveAngle(sample.linear_acceleration_mps2, dtSeconds);

        const uint64_t minContactUs = (stepCount_ == 0) ? MIN_BLOCK_PUSH_US : MIN_STEP_CONTACT_US;
        const bool readyForToeoff = (contactDurationUs >= minContactUs) && (stepCount_ > 0 || sawBlockDrive_);

        if (readyForToeoff && azFilt <= STEP_TOEOFF_ACCEL_MPS2)
        {
            if (toeoffHoldStartUs_ == 0)
            {
                toeoffHoldStartUs_ = sample.timestamp_us;
            }

            if ((sample.timestamp_us - toeoffHoldStartUs_) >= TOEOFF_HOLD_US)
            {
                const uint64_t actualToeoffUs = toeoffHoldStartUs_;
                const uint64_t confirmedContactUs = (actualToeoffUs >= stepTouchdownTimestampUs_)
                    ? (actualToeoffUs - stepTouchdownTimestampUs_)
                    : contactDurationUs;

                if (stepCount_ < TARGET_BLOCK_STEPS)
                {
                    const float contactMs = static_cast<float>(confirmedContactUs) / 1000.0f;
                    stepContactTimesMs_[stepCount_] = contactMs;
                    stepDriveAnglesDeg_[stepCount_] = computeAccumulatedDriveAngleDeg(stepVertImpulse_, stepHorizImpulse_);

                    if (stepCount_ > 0)
                    {
                        runningContactSumMs_ += contactMs;
                        ++runningContactCount_;
                        const float stepPeriodMs = lastAerialDurationMs_ + contactMs;
                        stepStrideRatesHz_[stepCount_] = (stepPeriodMs > 1.0f) ? (1000.0f / stepPeriodMs) : 0.0f;
                    }
                    else
                    {
                        stepStrideRatesHz_[stepCount_] = 0.0f;
                    }

                    ++stepCount_;
                }

                if (stepCount_ >= TARGET_BLOCK_STEPS)
                {
                    return finalizeBlockStart(output);
                }

                phase_ = Phase::FirstStepsAerial;
                stepToeoffTimestampUs_ = actualToeoffUs;
                toeoffHoldStartUs_ = 0;
                candidateTouchdownUs_ = 0;
                resetStepAngleAccumulators();
            }
        }
        else
        {
            toeoffHoldStartUs_ = 0;
        }

        return false;
    }

    bool BlockStartAnalyzer::HandleFirstStepsAerial(const KinematicSample& sample, float azFilt, bool stationary, BlockStartMetrics& output)
    {
        const uint64_t aerialDurationUs = (sample.timestamp_us >= stepToeoffTimestampUs_)
            ? (sample.timestamp_us - stepToeoffTimestampUs_)
            : 0;
        if (stationary || aerialDurationUs > MAX_STEP_AERIAL_US)
        {
            return finalizeBlockStart(output);
        }

        if (aerialDurationUs < MIN_STEP_AERIAL_US)
        {
            candidateTouchdownUs_ = 0;
            return false;
        }

        if (sample.linear_acceleration_mps2.z >= STEP_TOUCHDOWN_ONSET_RAW_MPS2)
        {
            if (candidateTouchdownUs_ == 0)
            {
                candidateTouchdownUs_ = sample.timestamp_us;
            }
        }
        else if (sample.linear_acceleration_mps2.z < STEP_TOUCHDOWN_RESET_RAW_MPS2)
        {
            candidateTouchdownUs_ = 0;
        }

        if (sample.linear_acceleration_mps2.z >= STEP_TOUCHDOWN_ACCEL_MPS2 &&
            azFilt >= STEP_TOUCHDOWN_CONFIRM_FILT_MPS2)
        {
            const uint64_t actualTdUs = (candidateTouchdownUs_ != 0 &&
                                         candidateTouchdownUs_ >= stepToeoffTimestampUs_ &&
                                         (candidateTouchdownUs_ - stepToeoffTimestampUs_) >= MIN_STEP_AERIAL_US &&
                                         sample.timestamp_us >= candidateTouchdownUs_ &&
                                         (sample.timestamp_us - candidateTouchdownUs_) <= TOUCHDOWN_WINDOW_US)
                ? candidateTouchdownUs_
                : sample.timestamp_us;
            const float aerialMs = (actualTdUs >= stepToeoffTimestampUs_)
                ? (static_cast<float>(actualTdUs - stepToeoffTimestampUs_) / 1000.0f)
                : 0.0f;
            lastAerialDurationMs_ = aerialMs;
            aerialTimeSumMs_ += aerialMs;
            ++aerialCount_;

            phase_ = Phase::FirstStepsStance;
            stepTouchdownTimestampUs_ = actualTdUs;
            candidateTouchdownUs_ = 0;
            toeoffHoldStartUs_ = 0;
            resetStepAngleAccumulators();
        }

        return false;
    }

    bool BlockStartAnalyzer::finalizeBlockStart(BlockStartMetrics& output)
    {
        // Reject false triggers (e.g. kneeling into blocks or rising into SET) so they
        // never lock out the real explosive launch.
        const bool isRealLaunch = (stepCount_ >= 2) ||
            (stepCount_ >= 1 && peakDriveAccelMps2_ >= MIN_VALID_DRIVE_ACCEL_MPS2);
        if (!isRealLaunch || startTimestampUs_ == 0)
        {
            resetCurrentStart();
            return false;
        }

        lastCompletedStart_ = {};
        lastCompletedStart_.step_count = stepCount_;
        lastCompletedStart_.start_timestamp_us = startTimestampUs_;
        for (uint32_t i = 0; i < stepCount_ && i < TARGET_BLOCK_STEPS; ++i)
        {
            lastCompletedStart_.step_contact_time_ms[i] = stepContactTimesMs_[i];
            lastCompletedStart_.step_pitch_deg[i] = stepDriveAnglesDeg_[i];
            lastCompletedStart_.step_stride_rate_hz[i] = stepStrideRatesHz_[i];
        }
        if (runningContactCount_ > 0 && aerialCount_ > 0)
        {
            const float meanContactMs = runningContactSumMs_ / static_cast<float>(runningContactCount_);
            const float meanAerialMs = aerialTimeSumMs_ / static_cast<float>(aerialCount_);
            const float meanPeriodMs = meanContactMs + meanAerialMs;
            lastCompletedStart_.stride_rate_hz = (meanPeriodMs > 1.0f) ? (1000.0f / meanPeriodMs) : 0.0f;
        }
        lastCompletedStart_.set_pitch_deg = setPitchDeg_;
        lastCompletedStart_.peak_drive_accel_mps2 = peakDriveAccelMps2_;
        lastCompletedStart_.valid = true;

        output = lastCompletedStart_;
        resetCurrentStart();
        return true;
    }
}
