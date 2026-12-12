#pragma once

#include <cstdint>

namespace vbt::processing
{
    // Lightweight 1st-order low-pass filter for vertical acceleration contact-envelope detection.
    class ContactEnvelopeFilter
    {
    public:
        void reset()
        {
            initialized_ = false;
            prevTimestampUs_ = 0;
            value_ = 0.0f;
        }

        float update(float rawValue, uint64_t timestampUs, float cutoffHz, uint64_t maxGapUs)
        {
            if (!initialized_ || timestampUs <= prevTimestampUs_ || (timestampUs - prevTimestampUs_) > maxGapUs)
            {
                value_ = rawValue;
                initialized_ = true;
            }
            else
            {
                const float dt = static_cast<float>(timestampUs - prevTimestampUs_) / 1000000.0f;
                constexpr float kTwoPi = 6.28318530718f;
                const float rc = 1.0f / (kTwoPi * cutoffHz);
                const float alpha = dt / (rc + dt);
                value_ += alpha * (rawValue - value_);
            }
            prevTimestampUs_ = timestampUs;
            return value_;
        }

        float dtSecondsSincePrevious(uint64_t timestampUs, uint64_t maxGapUs, float fallbackDt = 0.002f) const
        {
            if (initialized_ && timestampUs > prevTimestampUs_ && (timestampUs - prevTimestampUs_) <= maxGapUs)
            {
                return static_cast<float>(timestampUs - prevTimestampUs_) / 1000000.0f;
            }
            return fallbackDt;
        }

        float value() const { return value_; }
        bool initialized() const { return initialized_; }

    private:
        bool initialized_{false};
        uint64_t prevTimestampUs_{0};
        float value_{0.0f};
    };
}
