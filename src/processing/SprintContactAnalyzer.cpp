#include "processing/SprintContactAnalyzer.h"

#include <algorithm>
#include <cmath>

namespace vbt::processing
{
    void SprintContactAnalyzer::onReset()
    {
        resetCurrentBout();
        contactFilter_.reset();
        lastCompletedSprint_ = {};
    }

    void SprintContactAnalyzer::resetCurrentBout()
    {
        phase_ = Phase::Idle;
        sawPropulsion_ = false;
        stillStartTimestampUs_ = 0;
        armedFromStill_ = false;
        startedFromStill_ = false;
        movementStartTimestampUs_ = 0;
        candidateTouchdownUs_ = 0;
        inToeoffTrough_ = false;
        toeoffTroughMinAz_ = 0.0f;
        toeoffTroughTimestampUs_ = 0;
        stepCount_ = 0;
        flightCount_ = 0;

        sprintStartTimestampUs_ = 0;
        lastStepEventTimestampUs_ = 0;
        touchdownTimestampUs_ = 0;
        toeoffTimestampUs_ = 0;

        lastContactTimeMs_ = 0.0f;
        contactTimeSumMs_ = 0.0f;
        minContactTimeMs_ = 0.0f;
        flightTimeSumMs_ = 0.0f;

        oddStepContactSumMs_ = 0.0f;
        oddStepCount_ = 0;
        evenStepContactSumMs_ = 0.0f;
        evenStepCount_ = 0;
    }

    bool SprintContactAnalyzer::onFinishRecording(ActivityOutput& output)
    {
        if (stepCount_ >= MIN_VALID_SPRINT_STEPS)
        {
            return finalizeSprintBout(lastSampleTimestampUs(), output.sprint);
        }
        resetCurrentBout();
        if (lastCompletedSprint_.valid)
        {
            output.sprint = lastCompletedSprint_;
            return true;
        }
        return false;
    }

    bool SprintContactAnalyzer::onSample(const KinematicSample& sample, bool stationary, ActivityOutput& output)
    {
        const float azRaw = sample.linear_acceleration_mps2.z;
        const float azFilt = contactFilter_.update(azRaw, sample.timestamp_us, CONTACT_LPF_CUTOFF_HZ, MAX_LPF_GAP_US);

        switch (phase_)
        {
            case Phase::Idle:   handleIdle(sample, azFilt, stationary); break;
            case Phase::Stance: return handleStance(azRaw, azFilt, sample.timestamp_us, stationary, output.sprint);
            case Phase::Aerial: return handleAerial(azRaw, azFilt, sample.timestamp_us, stationary, output.sprint);
            default: resetCurrentBout(); break;
        }

        output.sprint = lastCompletedSprint_;
        return false;
    }

    void SprintContactAnalyzer::handleIdle(const KinematicSample& sample, float azFilt, bool stationary)
    {
        const uint64_t timestampUs = sample.timestamp_us;
        const float azRaw = sample.linear_acceleration_mps2.z;
        const float totalAccel = sample.linear_acceleration_mps2.magnitude();

        // Arm movement-triggered start when the athlete holds still for 300 ms (like Block Start SET),
        // then stamp exact first movement once total acceleration crosses 4.0 m/s^2.
        const bool calm = stationary || (totalAccel <= STILL_CALM_ACCEL_MPS2);
        if (calm)
        {
            if (stillStartTimestampUs_ == 0)
            {
                stillStartTimestampUs_ = timestampUs;
            }
            if ((timestampUs - stillStartTimestampUs_) >= STILL_HOLD_DURATION_US)
            {
                armedFromStill_ = true;
                movementStartTimestampUs_ = 0;
            }
        }
        else
        {
            stillStartTimestampUs_ = 0;
            if (armedFromStill_ && totalAccel >= LAUNCH_MOVEMENT_ACCEL_MPS2)
            {
                movementStartTimestampUs_ = timestampUs;
                armedFromStill_ = false;
            }
        }

        if (stationary)
        {
            candidateTouchdownUs_ = 0;
            return;
        }

        if (azFilt >= TOUCHDOWN_ONSET_ACCEL_MPS2)
        {
            if (candidateTouchdownUs_ == 0)
            {
                candidateTouchdownUs_ = timestampUs;
            }
        }
        else if (azFilt < 0.0f)
        {
            candidateTouchdownUs_ = 0;
        }

        if (azRaw >= TOUCHDOWN_IMPACT_ACCEL_MPS2 || azFilt >= TOUCHDOWN_CONFIRM_FILT_MPS2)
        {
            const uint64_t tdUs = (candidateTouchdownUs_ != 0) ? candidateTouchdownUs_ : timestampUs;
            const bool hasRecentLaunch = (movementStartTimestampUs_ != 0 &&
                                          tdUs >= movementStartTimestampUs_ &&
                                          (tdUs - movementStartTimestampUs_) <= MAX_LAUNCH_TO_STEP_US);
            phase_ = Phase::Stance;
            startedFromStill_ = hasRecentLaunch;
            sprintStartTimestampUs_ = hasRecentLaunch ? movementStartTimestampUs_ : tdUs;
            touchdownTimestampUs_ = tdUs;
            lastStepEventTimestampUs_ = tdUs;
            sawPropulsion_ = (azRaw >= PROPULSION_ACCEL_MPS2);
            candidateTouchdownUs_ = 0;
            inToeoffTrough_ = false;
            toeoffTroughMinAz_ = 0.0f;
            toeoffTroughTimestampUs_ = 0;
        }
    }

    bool SprintContactAnalyzer::handleStance(float azRaw, float azFilt, uint64_t timestampUs, bool stationary, SprintContactMetrics& output)
    {
        const uint64_t contactDuration = (timestampUs >= touchdownTimestampUs_) ? (timestampUs - touchdownTimestampUs_) : 0;

        if (stationary || contactDuration > MAX_CONTACT_TIME_US)
        {
            return finalizeSprintBout(timestampUs, output);
        }

        if (azRaw >= PROPULSION_ACCEL_MPS2) sawPropulsion_ = true;

        if (contactDuration >= MIN_CONTACT_TIME_US && sawPropulsion_)
        {
            if (!inToeoffTrough_)
            {
                if (azFilt <= TOEOFF_UNLOAD_FILT_MPS2 && azRaw <= TOEOFF_UNLOAD_RAW_MPS2)
                {
                    inToeoffTrough_ = true;
                    toeoffTroughMinAz_ = azRaw;
                    toeoffTroughTimestampUs_ = timestampUs;
                }
            }
            else if (azRaw > TOEOFF_ABORT_RAW_MPS2)
            {
                // Mid-stance dip bounced back up; athlete is still on the ground.
                inToeoffTrough_ = false;
                toeoffTroughMinAz_ = 0.0f;
                toeoffTroughTimestampUs_ = 0;
            }
            else if (azRaw < toeoffTroughMinAz_)
            {
                toeoffTroughMinAz_ = azRaw;
                toeoffTroughTimestampUs_ = timestampUs;
            }
            else if (((azRaw >= (toeoffTroughMinAz_ + TOEOFF_REBOUND_DELTA_MPS2)) ||
                      ((timestampUs - toeoffTroughTimestampUs_) >= TOEOFF_HOLD_US)) &&
                     toeoffTroughTimestampUs_ >= touchdownTimestampUs_ &&
                     (toeoffTroughTimestampUs_ - touchdownTimestampUs_) >= MIN_CONTACT_TIME_US)
            {
                const uint64_t actualToeoffUs = toeoffTroughTimestampUs_;
                const uint64_t confirmedContactUs = actualToeoffUs - touchdownTimestampUs_;
                const float contactTimeMs = static_cast<float>(confirmedContactUs) / 1000.0f;
                recordCompletedContact(contactTimeMs);
                phase_ = Phase::Aerial;
                toeoffTimestampUs_ = actualToeoffUs;
                lastStepEventTimestampUs_ = actualToeoffUs;
                inToeoffTrough_ = false;
                toeoffTroughMinAz_ = 0.0f;
                toeoffTroughTimestampUs_ = 0;
                candidateTouchdownUs_ = 0;
            }
        }
        else
        {
            inToeoffTrough_ = false;
            toeoffTroughMinAz_ = 0.0f;
            toeoffTroughTimestampUs_ = 0;
        }
        
        return false; 
    }

    bool SprintContactAnalyzer::handleAerial(float azRaw, float azFilt, uint64_t timestampUs, bool stationary, SprintContactMetrics& output)
    {
        const uint64_t flightDuration = (timestampUs >= toeoffTimestampUs_) ? (timestampUs - toeoffTimestampUs_) : 0;

        if (stationary || flightDuration > MAX_FLIGHT_TIME_US ||
            (timestampUs >= lastStepEventTimestampUs_ && (timestampUs - lastStepEventTimestampUs_) > SPRINT_END_TIMEOUT_US))
        {
            return finalizeSprintBout(timestampUs, output);
        }
        
        if (flightDuration < MIN_FLIGHT_TIME_US)
        {
            candidateTouchdownUs_ = 0;
            return false;
        }

        if (azRaw >= AERIAL_TOUCHDOWN_ONSET_RAW_MPS2)
        {
            if (candidateTouchdownUs_ == 0)
            {
                candidateTouchdownUs_ = timestampUs;
            }
        }
        else if (azRaw < AERIAL_TOUCHDOWN_RESET_RAW_MPS2)
        {
            candidateTouchdownUs_ = 0;
        }

        if (azRaw >= TOUCHDOWN_IMPACT_ACCEL_MPS2 && azFilt >= TOUCHDOWN_ONSET_ACCEL_MPS2)
        {
            const uint64_t actualTdUs = (candidateTouchdownUs_ != 0 &&
                                         candidateTouchdownUs_ >= toeoffTimestampUs_ &&
                                         (candidateTouchdownUs_ - toeoffTimestampUs_) >= MIN_FLIGHT_TIME_US &&
                                         timestampUs >= candidateTouchdownUs_ &&
                                         (timestampUs - candidateTouchdownUs_) <= TOUCHDOWN_WINDOW_US)
                ? candidateTouchdownUs_
                : timestampUs;
            const float flightTimeMs = static_cast<float>(actualTdUs - toeoffTimestampUs_) / 1000.0f;
            flightTimeSumMs_ += flightTimeMs;
            ++flightCount_;
            phase_ = Phase::Stance;
            touchdownTimestampUs_ = actualTdUs;
            lastStepEventTimestampUs_ = actualTdUs;
            sawPropulsion_ = true;
            candidateTouchdownUs_ = 0;
            inToeoffTrough_ = false;
            toeoffTroughMinAz_ = 0.0f;
            toeoffTroughTimestampUs_ = 0;
        }

        return false;
    }

    void SprintContactAnalyzer::recordCompletedContact(float contactTimeMs)
    {
        if (stepCount_ < MAX_TRACKED_STEPS) stepContactTimesMs_[stepCount_] = contactTimeMs;
        ++stepCount_;
        lastContactTimeMs_ = contactTimeMs;
        contactTimeSumMs_ += contactTimeMs;
        if(stepCount_ == 1) minContactTimeMs_ = contactTimeMs;
        minContactTimeMs_ = std::min(contactTimeMs, minContactTimeMs_);

        if(stepCount_ % 2 == 1)
        {
            oddStepContactSumMs_ += contactTimeMs;
            oddStepCount_++;
        }
        else
        {
            evenStepContactSumMs_ += contactTimeMs;
            ++evenStepCount_;
        }
    }

    bool SprintContactAnalyzer::finalizeSprintBout(uint64_t timestampUs, SprintContactMetrics& output)
    {
        if(stepCount_ < MIN_VALID_SPRINT_STEPS) 
        {
            resetCurrentBout();
            return false;
        }

        output = {};
        output.step_count = stepCount_;
        output.sprint_start_timestamp_us = sprintStartTimestampUs_;
        output.sprint_end_timestamp_us = timestampUs;
        output.last_contact_time_ms = lastContactTimeMs_;
        output.min_contact_time_ms = minContactTimeMs_;
        output.mean_contact_time_ms = contactTimeSumMs_ / static_cast<float>(stepCount_);
        output.mean_flight_time_ms = (flightCount_ > 0) ? (flightTimeSumMs_ / static_cast<float>(flightCount_)) : 0.0f;

        const float stepPeriodSeconds = (output.mean_contact_time_ms + output.mean_flight_time_ms) / 1000.0f;
        output.step_frequency_hz = (stepPeriodSeconds > 0.0f) ? (1.0f / stepPeriodSeconds) : 0.0f;

        if(oddStepCount_ > 0 && evenStepCount_ > 0 && output.mean_contact_time_ms > 0.0f)
        {
            const float oddMean = oddStepContactSumMs_ / static_cast<float>(oddStepCount_);
            const float evenMean = evenStepContactSumMs_ / static_cast<float>(evenStepCount_);
            output.odd_even_asymmetry_percent = 100.0f * std::fabs(oddMean - evenMean) / output.mean_contact_time_ms;
        }

        const uint32_t trackedSteps = std::min(stepCount_, MAX_TRACKED_STEPS);
        const uint32_t half = trackedSteps / 2;
        if(half > 0)
        {
            float firstHalfSumMs = 0.0f;
            float secondHalfSumMs = 0.0f;
            for(uint32_t i = 0; i < half; ++i)
            {
                firstHalfSumMs += stepContactTimesMs_[i];
                secondHalfSumMs += stepContactTimesMs_[trackedSteps - half + i];
            }
            output.contact_drift_ms = (secondHalfSumMs - firstHalfSumMs) / static_cast<float>(half);
        }

        output.started_from_still = startedFromStill_;
        output.valid = true;
        lastCompletedSprint_ = output;
        resetCurrentBout();
        return true;
    }
}
