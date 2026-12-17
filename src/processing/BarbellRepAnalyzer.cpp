#include "processing/BarbellRepAnalyzer.h"

#include <cmath>

namespace
{
    constexpr float ACCEL_TO_CENTI = 100.0f;
    constexpr float CENTI_TO_ACCEL = 0.01f;
    constexpr uint32_t MAX_U16_DT_US = 65535u;
    constexpr uint32_t MIN_CYCLE_SAMPLES_FOR_RECONSTRUCTION = 10u;

    float clampBarbellAccel(float az)
    {
        if (az < vbt::processing::BarbellRepAnalyzer::MIN_BARBELL_ACCEL_MPS2)
        {
            return vbt::processing::BarbellRepAnalyzer::MIN_BARBELL_ACCEL_MPS2;
        }
        if (az > vbt::processing::BarbellRepAnalyzer::MAX_BARBELL_ACCEL_MPS2)
        {
            return vbt::processing::BarbellRepAnalyzer::MAX_BARBELL_ACCEL_MPS2;
        }
        return az;
    }

    int16_t encodeCentiAccel(float az)
    {
        const float scaled = az * ACCEL_TO_CENTI;
        if (scaled >= 32767.0f) return 32767;
        if (scaled <= -32768.0f) return -32768;
        return static_cast<int16_t>(std::lround(scaled));
    }
}

namespace vbt::processing
{
    void BarbellRepAnalyzer::onReset()
    {
        resetCurrentRep();
        trackerInitialized_ = false;
        prevTrackerTimestampUs_ = 0;
        previousTrackAccelMps2_ = 0.0f;
        trackVelocityMps_ = 0.0f;
        trackPositionM_ = 0.0f;
        repCount_ = 0;
        setMeanVelocitySum_ = 0.0f;
        lastCompletedRep_ = {};
    }

    void BarbellRepAnalyzer::resetCurrentRep()
    {
        phase_ = RepPhase::Idle;
        repStartTimestampUs_ = 0;
        concentricStartTimestampUs_ = 0;
        minPositionZ_ = 0.0f;
        maxPositionZ_ = 0.0f;
        cycleSampleCount_ = 0;
    }

    void BarbellRepAnalyzer::decimateCycleBuffer()
    {
        uint32_t dst = 0;
        for (uint32_t i = 0; i + 1 < cycleSampleCount_; i += 2)
        {
            const int32_t avgAz = (static_cast<int32_t>(cycleSamples_[i].azCentiMps2) +
                                   static_cast<int32_t>(cycleSamples_[i + 1].azCentiMps2)) / 2;
            uint32_t sumDt = static_cast<uint32_t>(cycleSamples_[i].dtUs) +
                             static_cast<uint32_t>(cycleSamples_[i + 1].dtUs);
            if (sumDt > MAX_U16_DT_US) sumDt = MAX_U16_DT_US;

            cycleSamples_[dst].azCentiMps2 = static_cast<int16_t>(avgAz);
            cycleSamples_[dst].dtUs = static_cast<uint16_t>(sumDt);
            ++dst;
        }
        cycleSampleCount_ = dst;
    }

    void BarbellRepAnalyzer::recordCycleSample(float clampedAz, uint64_t intervalUs)
    {
        if (cycleSampleCount_ >= MAX_CYCLE_SAMPLES)
        {
            decimateCycleBuffer();
        }
        const uint32_t dtClamped = (intervalUs > MAX_U16_DT_US) ? MAX_U16_DT_US : static_cast<uint32_t>(intervalUs);
        cycleSamples_[cycleSampleCount_].azCentiMps2 = encodeCentiAccel(clampedAz);
        cycleSamples_[cycleSampleCount_].dtUs = static_cast<uint16_t>(dtClamped);
        ++cycleSampleCount_;
    }

    bool BarbellRepAnalyzer::updateTracker(float clampedAz, float rawAz, uint64_t timestampUs, bool stationary, uint64_t& intervalUsOut)
    {
        intervalUsOut = 0;

        if (!trackerInitialized_)
        {
            trackerInitialized_ = true;
            prevTrackerTimestampUs_ = timestampUs;
            previousTrackAccelMps2_ = clampedAz;
            trackVelocityMps_ = 0.0f;
            trackPositionM_ = 0.0f;
            return false;
        }

        if (timestampUs <= prevTrackerTimestampUs_)
        {
            return false;
        }

        const uint64_t intervalUs = timestampUs - prevTrackerTimestampUs_;
        prevTrackerTimestampUs_ = timestampUs;

        if (intervalUs > MAX_SAMPLE_INTERVAL_US)
        {
            trackVelocityMps_ = 0.0f;
            previousTrackAccelMps2_ = clampedAz;
            resetCurrentRep();
            return false;
        }

        intervalUsOut = intervalUs;
        const float dt = static_cast<float>(intervalUs) / 1000000.0f;

        if (stationary)
        {
            trackVelocityMps_ = 0.0f;
        }
        else
        {
            const float prevV = trackVelocityMps_;
            trackVelocityMps_ += 0.5f * (previousTrackAccelMps2_ + clampedAz) * dt;
            // Only apply fast calm leak while Idle between reps so slow controlled descents are not crushed.
            const float tau = (phase_ == RepPhase::Idle && std::fabs(rawAz) <= CALM_ACCEL_THRESHOLD_MPS2)
                ? CALM_VELOCITY_LEAK_TAU_S
                : ACTIVE_VELOCITY_LEAK_TAU_S;
            const float decay = 1.0f - (dt / tau);
            trackVelocityMps_ *= (decay > 0.0f) ? decay : 0.0f;
            trackPositionM_ += 0.5f * (prevV + trackVelocityMps_) * dt;
        }

        previousTrackAccelMps2_ = clampedAz;
        return true;
    }

    bool BarbellRepAnalyzer::finalizeRep(uint64_t timestampUs, RepMetrics& output)
    {
        const uint32_t n = cycleSampleCount_;
        if (n < MIN_CYCLE_SAMPLES_FOR_RECONSTRUCTION)
        {
            resetCurrentRep();
            return false;
        }

        // Pass 1: Total cycle duration and raw velocity integral (for v(t0) = v(t1) = 0).
        float totalTimeS = 0.0f;
        float dvTotal = 0.0f;
        float prevAz = static_cast<float>(cycleSamples_[0].azCentiMps2) * CENTI_TO_ACCEL;

        for (uint32_t i = 1; i < n; ++i)
        {
            const float dt = static_cast<float>(cycleSamples_[i].dtUs) / 1000000.0f;
            const float az = static_cast<float>(cycleSamples_[i].azCentiMps2) * CENTI_TO_ACCEL;
            totalTimeS += dt;
            dvTotal += 0.5f * (prevAz + az) * dt;
            prevAz = az;
        }

        if (totalTimeS <= 0.05f)
        {
            resetCurrentRep();
            return false;
        }

        const float azBias = dvTotal / totalTimeS;

        // Pass 2: Integrate drift-free velocity and compute net displacement (for p(t1) = p(t0) = 0).
        float v = 0.0f;
        float dpTotal = 0.0f;
        prevAz = static_cast<float>(cycleSamples_[0].azCentiMps2) * CENTI_TO_ACCEL - azBias;

        for (uint32_t i = 1; i < n; ++i)
        {
            const float dt = static_cast<float>(cycleSamples_[i].dtUs) / 1000000.0f;
            const float az = static_cast<float>(cycleSamples_[i].azCentiMps2) * CENTI_TO_ACCEL - azBias;
            const float prevV = v;
            v += 0.5f * (prevAz + az) * dt;
            dpTotal += 0.5f * (prevV + v) * dt;
            prevAz = az;
        }

        const float vBias = dpTotal / totalTimeS;

        // Pass 3: Find exact bottom of rep (minimum position p(t)) and exact concentric metrics.
        v = 0.0f;
        float p = 0.0f;
        float minP = 0.0f;
        uint32_t bottomIdx = 0;
        uint64_t elapsedUs = 0;
        uint64_t bottomElapsedUs = 0;
        prevAz = static_cast<float>(cycleSamples_[0].azCentiMps2) * CENTI_TO_ACCEL - azBias;

        for (uint32_t i = 1; i < n; ++i)
        {
            const uint32_t dtUs = cycleSamples_[i].dtUs;
            const float dt = static_cast<float>(dtUs) / 1000000.0f;
            const float az = static_cast<float>(cycleSamples_[i].azCentiMps2) * CENTI_TO_ACCEL - azBias;
            const float prevVCorr = v - vBias;
            v += 0.5f * (prevAz + az) * dt;
            const float vCorr = v - vBias;
            p += 0.5f * (prevVCorr + vCorr) * dt;
            elapsedUs += dtUs;
            prevAz = az;

            if (p < minP)
            {
                minP = p;
                bottomIdx = i;
                bottomElapsedUs = elapsedUs;
            }
        }

        // Pass 4: Extract concentric peak velocity, top zero-crossing, ROM, and mean velocity.
        v = 0.0f;
        p = 0.0f;
        prevAz = static_cast<float>(cycleSamples_[0].azCentiMps2) * CENTI_TO_ACCEL - azBias;
        elapsedUs = 0;

        float peakVelocityMps = 0.0f;
        float peakAccelMps2 = 0.0f;
        float maxConcentricP = minP;
        bool reachedPeak = false;
        uint64_t topElapsedUs = bottomElapsedUs;
        float topP = minP;

        for (uint32_t i = 1; i < n; ++i)
        {
            const uint32_t dtUs = cycleSamples_[i].dtUs;
            const float dt = static_cast<float>(dtUs) / 1000000.0f;
            const float rawClampedAz = static_cast<float>(cycleSamples_[i].azCentiMps2) * CENTI_TO_ACCEL;
            const float az = rawClampedAz - azBias;
            const float prevVCorr = v - vBias;
            v += 0.5f * (prevAz + az) * dt;
            const float vCorr = v - vBias;
            p += 0.5f * (prevVCorr + vCorr) * dt;
            elapsedUs += dtUs;
            prevAz = az;

            if (i < bottomIdx) continue;

            if (rawClampedAz > peakAccelMps2) peakAccelMps2 = rawClampedAz;

            if (vCorr > peakVelocityMps)
            {
                peakVelocityMps = vCorr;
                reachedPeak = true;
            }

            if (p > maxConcentricP) maxConcentricP = p;

            topElapsedUs = elapsedUs;
            topP = p;

            // Stop at the first downward zero-crossing after peak concentric velocity.
            if (reachedPeak && vCorr <= 0.0f)
            {
                break;
            }
        }

        const uint64_t concentricDurationUs = (topElapsedUs > bottomElapsedUs) ? (topElapsedUs - bottomElapsedUs) : 0;
        const float rangeOfMotionM = (topP > maxConcentricP ? topP : maxConcentricP) - minP;

        if (concentricDurationUs < MIN_CONCENTRIC_DURATION_US ||
            rangeOfMotionM < MIN_RANGE_OF_MOTION_M ||
            peakVelocityMps <= 0.05f)
        {
            resetCurrentRep();
            return false;
        }

        const float concentricDurationS = static_cast<float>(concentricDurationUs) / 1000000.0f;
        const float meanVelocity = (topP - minP) / concentricDurationS;
        if (meanVelocity <= 0.01f)
        {
            resetCurrentRep();
            return false;
        }

        const uint32_t repIndex = repCount_;
        ++repCount_;
        setMeanVelocitySum_ += meanVelocity;

        const uint64_t totalElapsedUs = elapsedUs;
        const uint64_t cycleStartUs = (timestampUs > totalElapsedUs) ? (timestampUs - totalElapsedUs) : repStartTimestampUs_;
        const uint64_t concStartUs = cycleStartUs + bottomElapsedUs;
        const uint64_t concEndUs = cycleStartUs + topElapsedUs;

        RepMetrics completed = lastCompletedRep_;
        completed.rep_number = repCount_;
        completed.start_timestamp_us = cycleStartUs;
        completed.concentric_start_us = concStartUs;
        completed.concentric_end_us = concEndUs;
        completed.end_timestamp_us = concEndUs;
        completed.mean_concentric_velocity_mps = meanVelocity;
        completed.peak_concentric_velocity_mps = peakVelocityMps;
        completed.peak_concentric_accel_mps2 = peakAccelMps2;
        completed.range_of_motion_m = rangeOfMotionM;

        if (repIndex < RepMetrics::MAX_SET_REPS)
        {
            completed.rep_mean_velocity_mps[repIndex] = meanVelocity;
            completed.rep_peak_velocity_mps[repIndex] = peakVelocityMps;
        }

        if (meanVelocity > completed.best_mean_velocity_mps)
        {
            completed.best_mean_velocity_mps = meanVelocity;
        }

        completed.set_mean_velocity_mps = setMeanVelocitySum_ / static_cast<float>(repCount_);

        if (completed.best_mean_velocity_mps > 0.001f)
        {
            const float drop = completed.best_mean_velocity_mps - meanVelocity;
            completed.velocity_loss_percent = (drop > 0.0f) ? (100.0f * drop / completed.best_mean_velocity_mps) : 0.0f;
        }

        completed.phase = RepPhase::Idle;
        completed.valid = true;

        lastCompletedRep_ = completed;
        output = completed;

        resetCurrentRep();
        return true;
    }

    bool BarbellRepAnalyzer::onFinishRecording(ActivityOutput& output)
    {
        if (phase_ == RepPhase::Concentric)
        {
            finalizeRep(lastSampleTimestampUs(), output.rep);
        }
        else
        {
            resetCurrentRep();
        }

        if (repCount_ > 0)
        {
            output.rep = lastCompletedRep_;
            return true;
        }

        return false;
    }

    bool BarbellRepAnalyzer::onSample(const KinematicSample& sample, bool stationary, ActivityOutput& output)
    {
        const float rawAz = sample.linear_acceleration_mps2.z;
        const float clampedAz = clampBarbellAccel(rawAz);
        uint64_t intervalUs = 0;

        if (!updateTracker(clampedAz, rawAz, sample.timestamp_us, stationary, intervalUs))
        {
            output.rep = lastCompletedRep_;
            output.rep.phase = phase_;
            return false;
        }

        const float vz = trackVelocityMps_;
        const float pz = trackPositionM_;
        bool completed = false;

        switch (phase_)
        {
            case RepPhase::Idle:
                HandleIdle(vz, pz, clampedAz, intervalUs, sample);
                break;

            case RepPhase::Eccentric:
                recordCycleSample(clampedAz, intervalUs);
                HandleEccentric(pz, vz, sample, stationary);
                break;

            case RepPhase::Concentric:
                recordCycleSample(clampedAz, intervalUs);
                completed = HandleConcentric(vz, sample, stationary, output.rep);
                break;

            default:
                resetCurrentRep();
                break;
        }

        if (completed)
        {
            return true;
        }

        output.rep = lastCompletedRep_;
        output.rep.phase = phase_;
        return false;
    }

    void BarbellRepAnalyzer::HandleIdle(float vz, float pz, float clampedAz, uint64_t intervalUs, const KinematicSample& sample)
    {
        // A rep must begin with an eccentric descent.
        // Upward unracking motion from Idle is ignored.
        if (vz <= ECCENTRIC_START_VELOCITY_MPS)
        {
            phase_ = RepPhase::Eccentric;
            repStartTimestampUs_ = sample.timestamp_us;
            minPositionZ_ = pz;
            maxPositionZ_ = pz;
            cycleSampleCount_ = 0;
            recordCycleSample(clampedAz, intervalUs);
        }
    }

    void BarbellRepAnalyzer::HandleEccentric(float pz, float vz, const KinematicSample& sample, bool stationary)
    {
        if (pz < minPositionZ_) minPositionZ_ = pz;

        if (sample.timestamp_us - repStartTimestampUs_ > MAX_PHASE_DURATION_US)
        {
            resetCurrentRep();
            return;
        }

        const float eccentricDropM = maxPositionZ_ - minPositionZ_;

        if (vz >= CONCENTRIC_START_VELOCITY_MPS)
        {
            if (eccentricDropM >= MIN_COARSE_ECCENTRIC_DROP_M)
            {
                phase_ = RepPhase::Concentric;
                concentricStartTimestampUs_ = sample.timestamp_us;
            }
            else
            {
                resetCurrentRep();
            }
        }
        else if (stationary && eccentricDropM < MIN_COARSE_ECCENTRIC_DROP_M)
        {
            resetCurrentRep();
        }
    }

    bool BarbellRepAnalyzer::HandleConcentric(float vz, const KinematicSample& sample, bool stationary, RepMetrics& output)
    {
        if (sample.timestamp_us - concentricStartTimestampUs_ > MAX_PHASE_DURATION_US)
        {
            resetCurrentRep();
            return false;
        }

        if (vz > CONCENTRIC_END_VELOCITY_MPS && !stationary)
        {
            return false;
        }

        return finalizeRep(sample.timestamp_us, output);
    }
}
