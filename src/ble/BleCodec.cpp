#include "ble/BleProtocol.h"

#include <cmath>

namespace vbt::ble
{
    namespace
    {
        void writeU16LE(uint8_t* dst, size_t offset, uint16_t v)
        {
            dst[offset]     = static_cast<uint8_t>(v & 0xFFu);
            dst[offset + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
        }

        void writeS16LE(uint8_t* dst, size_t offset, int16_t v)
        {
            writeU16LE(dst, offset, static_cast<uint16_t>(v));
        }

        void writeU32LE(uint8_t* dst, size_t offset, uint32_t v)
        {
            dst[offset]     = static_cast<uint8_t>(v & 0xFFu);
            dst[offset + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
            dst[offset + 2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
            dst[offset + 3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
        }

        uint16_t clampU64ToU16(uint64_t v)
        {
            return (v > 65535ull) ? static_cast<uint16_t>(65535u) : static_cast<uint16_t>(v);
        }

        uint32_t clampU64ToU32(uint64_t v)
        {
            return (v > 4294967295ull) ? static_cast<uint32_t>(4294967295u) : static_cast<uint32_t>(v);
        }

        uint16_t clampU32ToU16(uint32_t v)
        {
            return (v > 65535u) ? static_cast<uint16_t>(65535u) : static_cast<uint16_t>(v);
        }

        bool pushFrame(BleFrame* outFrames, size_t maxFrames, size_t& count, const BleFrame& frame)
        {
            if (outFrames == nullptr || count >= maxFrames) return false;
            outFrames[count++] = frame;
            return true;
        }
    }

    uint16_t u16Clamp(float val, float scale)
    {
        if (!std::isfinite(val) || !std::isfinite(scale)) return 0;
        const double scaled = static_cast<double>(val) * static_cast<double>(scale);
        if (scaled <= 0.0) return 0;
        if (scaled >= 65535.0) return 65535u;
        return static_cast<uint16_t>(std::llround(scaled));
    }

    int16_t s16Clamp(float val, float scale)
    {
        if (!std::isfinite(val) || !std::isfinite(scale)) return 0;
        const double scaled = static_cast<double>(val) * static_cast<double>(scale);
        if (scaled <= -32768.0) return static_cast<int16_t>(-32768);
        if (scaled >= 32767.0) return static_cast<int16_t>(32767);
        return static_cast<int16_t>(std::llround(scaled));
    }

    uint32_t u32Clamp(float val, float scale)
    {
        if (!std::isfinite(val) || !std::isfinite(scale)) return 0;
        const double scaled = static_cast<double>(val) * static_cast<double>(scale);
        if (scaled <= 0.0) return 0;
        if (scaled >= 4294967295.0) return 4294967295u;
        return static_cast<uint32_t>(std::llround(scaled));
    }

    bool isActivityResultValid(const vbt::ActivityOutput& res)
    {
        switch (res.mode)
        {
            case vbt::ActivityMode::BarbellVbt:    return res.rep.valid || res.rep.rep_number > 0;
            case vbt::ActivityMode::StandingJump:  return res.jump.valid || res.jump.jump_number > 0;
            case vbt::ActivityMode::HurdleContact: return res.hurdle.valid;
            case vbt::ActivityMode::SprintContact: return res.sprint.valid || res.gates.count >= 2;
            case vbt::ActivityMode::BlockStart:    return res.block_start.valid || res.gates.count >= 2;
            default:                               return false;
        }
    }

    BleFrame encodeStatusFrame(const BleStatusSnapshot& status)
    {
        BleFrame frame{};
        frame.len = static_cast<uint8_t>(STATUS_PAYLOAD_BYTES);

        uint8_t flags = 0;
        if (status.effort_in_progress) flags |= STATUS_FLAG_EFFORT_IN_PROGRESS;
        if (status.wifi_running)       flags |= STATUS_FLAG_WIFI_RUNNING;
        if (status.gates_running)      flags |= STATUS_FLAG_GATES_RUNNING;
        if (status.result_valid)       flags |= STATUS_FLAG_RESULT_VALID;

        frame.data[0] = PROTOCOL_VERSION;
        frame.data[1] = static_cast<uint8_t>(status.session_state);
        frame.data[2] = static_cast<uint8_t>(status.activity_mode);
        frame.data[3] = flags;
        writeU16LE(frame.data, 4, status.set_number);
        frame.data[6] = status.live_gates;
        frame.data[7] = (status.battery_pct <= 100u) ? status.battery_pct : BATTERY_UNAVAILABLE;
        frame.data[8] = status.live_count;
        frame.data[9] = 0;
        writeU16LE(frame.data, 10, status.result_seq);

        return frame;
    }

    size_t encodeResultFrames(
        const vbt::ActivityOutput& res,
        uint16_t resultSeq,
        BleFrame* outFrames,
        size_t maxFrames)
    {
        if (outFrames == nullptr || maxFrames == 0) return 0;

        const uint8_t seqLo = static_cast<uint8_t>(resultSeq & 0xFFu);
        const uint16_t setNum = clampU32ToU16(res.set_number);
        size_t frameCount = 0;

        switch (res.mode)
        {
            case vbt::ActivityMode::BarbellVbt:
            {
                const uint8_t repCount = (res.rep.rep_number < vbt::RepMetrics::MAX_SET_REPS)
                    ? static_cast<uint8_t>(res.rep.rep_number)
                    : static_cast<uint8_t>(vbt::RepMetrics::MAX_SET_REPS);

                const uint16_t concMs = (res.rep.concentric_end_us > res.rep.concentric_start_us)
                    ? clampU64ToU16((res.rep.concentric_end_us - res.rep.concentric_start_us) / 1000ull)
                    : 0;
                const uint16_t eccMs = (res.rep.concentric_start_us > res.rep.start_timestamp_us)
                    ? clampU64ToU16((res.rep.concentric_start_us - res.rep.start_timestamp_us) / 1000ull)
                    : 0;

                // 0x10 Barbell Summary (20 bytes)
                BleFrame sum{};
                sum.len = 20;
                sum.data[0] = PKT_BARBELL_SUMMARY;
                sum.data[1] = seqLo;
                sum.data[2] = 0;
                writeU16LE(sum.data, 3, setNum);
                sum.data[5] = repCount;
                writeU16LE(sum.data, 6,  u16Clamp(res.rep.best_mean_velocity_mps, 1000.0f));
                writeU16LE(sum.data, 8,  u16Clamp(res.rep.set_mean_velocity_mps, 1000.0f));
                writeU16LE(sum.data, 10, u16Clamp(res.rep.peak_concentric_velocity_mps, 1000.0f));
                writeU16LE(sum.data, 12, u16Clamp(res.rep.peak_concentric_accel_mps2, 100.0f));
                writeU16LE(sum.data, 14, u16Clamp(res.rep.velocity_loss_percent, 10.0f));
                writeU16LE(sum.data, 16, u16Clamp(res.rep.range_of_motion_m, 1000.0f));
                writeU16LE(sum.data, 18, concMs);
                pushFrame(outFrames, maxFrames, frameCount, sum);

                // 0x11 Barbell Extra (5 bytes)
                BleFrame extra{};
                extra.len = 5;
                extra.data[0] = PKT_BARBELL_EXTRA;
                extra.data[1] = seqLo;
                extra.data[2] = 0;
                writeU16LE(extra.data, 3, eccMs);
                pushFrame(outFrames, maxFrames, frameCount, extra);

                // 0x12 Barbell Rep Chunks (up to 3 reps/frame -> max 16 bytes)
                for (uint8_t start = 0; start < repCount; start = static_cast<uint8_t>(start + 3))
                {
                    const uint8_t remaining = static_cast<uint8_t>(repCount - start);
                    const uint8_t chunkCount = (remaining > 3u) ? 3u : remaining;

                    BleFrame chunk{};
                    chunk.len = static_cast<uint8_t>(4u + 4u * chunkCount);
                    chunk.data[0] = PKT_BARBELL_REPS;
                    chunk.data[1] = seqLo;
                    chunk.data[2] = start;
                    chunk.data[3] = chunkCount;

                    for (uint8_t i = 0; i < chunkCount; ++i)
                    {
                        const size_t off = 4u + static_cast<size_t>(i) * 4u;
                        writeU16LE(chunk.data, off,     u16Clamp(res.rep.rep_mean_velocity_mps[start + i], 1000.0f));
                        writeU16LE(chunk.data, off + 2, u16Clamp(res.rep.rep_peak_velocity_mps[start + i], 1000.0f));
                    }
                    pushFrame(outFrames, maxFrames, frameCount, chunk);
                }
                break;
            }

            case vbt::ActivityMode::StandingJump:
            {
                const uint8_t jumpCount = (res.jump.jump_number < vbt::JumpMetrics::MAX_SET_JUMPS)
                    ? static_cast<uint8_t>(res.jump.jump_number)
                    : static_cast<uint8_t>(vbt::JumpMetrics::MAX_SET_JUMPS);

                // 0x20 Jump Summary (16 bytes)
                BleFrame sum{};
                sum.len = 16;
                sum.data[0] = PKT_JUMP_SUMMARY;
                sum.data[1] = seqLo;
                sum.data[2] = 0;
                writeU16LE(sum.data, 3, setNum);
                sum.data[5] = jumpCount;
                writeU16LE(sum.data, 6,  u16Clamp(res.jump.best_jump_height_cm, 10.0f));
                writeU16LE(sum.data, 8,  u16Clamp(res.jump.mean_jump_height_cm, 10.0f));
                writeU16LE(sum.data, 10, u16Clamp(res.jump.flight_time_ms, 1.0f));
                writeU16LE(sum.data, 12, u16Clamp(res.jump.takeoff_velocity_mps, 1000.0f));
                writeU16LE(sum.data, 14, u16Clamp(res.jump.peak_velocity_mps, 1000.0f));
                pushFrame(outFrames, maxFrames, frameCount, sum);

                // 0x21 Jump Heights Chunk (4 + 2*count bytes, max 16 bytes)
                if (jumpCount > 0)
                {
                    BleFrame list{};
                    list.len = static_cast<uint8_t>(4u + 2u * jumpCount);
                    list.data[0] = PKT_JUMP_LIST;
                    list.data[1] = seqLo;
                    list.data[2] = 0;
                    list.data[3] = jumpCount;
                    for (uint8_t i = 0; i < jumpCount; ++i)
                    {
                        writeU16LE(list.data, 4u + static_cast<size_t>(i) * 2u, u16Clamp(res.jump.jump_heights_cm[i], 10.0f));
                    }
                    pushFrame(outFrames, maxFrames, frameCount, list);
                }
                break;
            }

            case vbt::ActivityMode::HurdleContact:
            {
                const uint8_t hopCount = (res.hurdle.contact_number < vbt::HurdleContactMetrics::MAX_SET_HURDLES)
                    ? static_cast<uint8_t>(res.hurdle.contact_number)
                    : static_cast<uint8_t>(vbt::HurdleContactMetrics::MAX_SET_HURDLES);

                // 0x30 Hurdle Summary (19 bytes)
                BleFrame sum{};
                sum.len = 19;
                sum.data[0] = PKT_HURDLE_SUMMARY;
                sum.data[1] = seqLo;
                sum.data[2] = 0;
                writeU16LE(sum.data, 3, setNum);
                sum.data[5] = hopCount;
                sum.data[6] = res.hurdle.valid ? 1u : 0u;
                writeU16LE(sum.data, 7,  u16Clamp(res.hurdle.best_rsi, 100.0f));
                writeU16LE(sum.data, 9,  u16Clamp(res.hurdle.mean_rsi, 100.0f));
                writeU16LE(sum.data, 11, u16Clamp(res.hurdle.min_contact_time_ms, 1.0f));
                writeU16LE(sum.data, 13, u16Clamp(res.hurdle.mean_contact_time_ms, 1.0f));
                writeU16LE(sum.data, 15, u16Clamp(res.hurdle.jump_height_cm, 10.0f));
                writeU16LE(sum.data, 17, u16Clamp(res.hurdle.flight_time_ms, 1.0f));
                pushFrame(outFrames, maxFrames, frameCount, sum);

                // 0x31 Hurdle Hops Chunk (up to 3 hops/frame -> max 16 bytes)
                for (uint8_t start = 0; start < hopCount; start = static_cast<uint8_t>(start + 3))
                {
                    const uint8_t remaining = static_cast<uint8_t>(hopCount - start);
                    const uint8_t chunkCount = (remaining > 3u) ? 3u : remaining;

                    BleFrame chunk{};
                    chunk.len = static_cast<uint8_t>(4u + 4u * chunkCount);
                    chunk.data[0] = PKT_HURDLE_HOPS;
                    chunk.data[1] = seqLo;
                    chunk.data[2] = start;
                    chunk.data[3] = chunkCount;

                    for (uint8_t i = 0; i < chunkCount; ++i)
                    {
                        const size_t off = 4u + static_cast<size_t>(i) * 4u;
                        writeU16LE(chunk.data, off,     u16Clamp(res.hurdle.hop_contact_time_ms[start + i], 1.0f));
                        writeU16LE(chunk.data, off + 2, u16Clamp(res.hurdle.hop_rsi[start + i], 100.0f));
                    }
                    pushFrame(outFrames, maxFrames, frameCount, chunk);
                }
                break;
            }

            case vbt::ActivityMode::SprintContact:
            {
                uint8_t sprintFlags = 0;
                if (res.sprint.valid)              sprintFlags |= SPRINT_FLAG_VALID;
                if (res.sprint.started_from_still) sprintFlags |= SPRINT_FLAG_STARTED_FROM_STILL;

                // 0x40 Sprint Summary (20 bytes)
                BleFrame sum{};
                sum.len = 20;
                sum.data[0] = PKT_SPRINT_SUMMARY;
                sum.data[1] = seqLo;
                sum.data[2] = 0;
                writeU16LE(sum.data, 3,  setNum);
                writeU16LE(sum.data, 5,  clampU32ToU16(res.sprint.step_count));
                sum.data[7] = sprintFlags;
                writeU16LE(sum.data, 8,  u16Clamp(res.sprint.mean_contact_time_ms, 1.0f));
                writeU16LE(sum.data, 10, u16Clamp(res.sprint.min_contact_time_ms, 1.0f));
                writeU16LE(sum.data, 12, u16Clamp(res.sprint.mean_flight_time_ms, 1.0f));
                writeU16LE(sum.data, 14, u16Clamp(res.sprint.step_frequency_hz, 100.0f));
                writeU16LE(sum.data, 16, u16Clamp(res.sprint.odd_even_asymmetry_percent, 10.0f));
                writeS16LE(sum.data, 18, s16Clamp(res.sprint.contact_drift_ms, 10.0f));
                pushFrame(outFrames, maxFrames, frameCount, sum);

                // 0x41 Sprint Extra (9 bytes)
                const uint32_t durationMs = (res.sprint.sprint_end_timestamp_us > res.sprint.sprint_start_timestamp_us)
                    ? clampU64ToU32((res.sprint.sprint_end_timestamp_us - res.sprint.sprint_start_timestamp_us) / 1000ull)
                    : 0;

                BleFrame extra{};
                extra.len = 9;
                extra.data[0] = PKT_SPRINT_EXTRA;
                extra.data[1] = seqLo;
                extra.data[2] = 0;
                writeU16LE(extra.data, 3, u16Clamp(res.sprint.last_contact_time_ms, 1.0f));
                writeU32LE(extra.data, 5, durationMs);
                pushFrame(outFrames, maxFrames, frameCount, extra);
                break;
            }

            case vbt::ActivityMode::BlockStart:
            {
                const uint8_t stepCount = (res.block_start.step_count < vbt::BlockStartMetrics::MAX_BLOCK_STEPS)
                    ? static_cast<uint8_t>(res.block_start.step_count)
                    : static_cast<uint8_t>(vbt::BlockStartMetrics::MAX_BLOCK_STEPS);

                // 0x50 Block Start Summary (13 bytes)
                BleFrame sum{};
                sum.len = 13;
                sum.data[0] = PKT_BLOCK_SUMMARY;
                sum.data[1] = seqLo;
                sum.data[2] = 0;
                writeU16LE(sum.data, 3, setNum);
                sum.data[5] = stepCount;
                sum.data[6] = res.block_start.valid ? 1u : 0u;
                writeU16LE(sum.data, 7,  u16Clamp(res.block_start.peak_drive_accel_mps2, 100.0f));
                writeS16LE(sum.data, 9,  s16Clamp(res.block_start.set_pitch_deg, 10.0f));
                writeU16LE(sum.data, 11, u16Clamp(res.block_start.stride_rate_hz, 100.0f));
                pushFrame(outFrames, maxFrames, frameCount, sum);

                // 0x51 Block Steps Chunk (up to 2 steps/frame -> max 16 bytes)
                for (uint8_t start = 0; start < stepCount; start = static_cast<uint8_t>(start + 2))
                {
                    const uint8_t remaining = static_cast<uint8_t>(stepCount - start);
                    const uint8_t chunkCount = (remaining > 2u) ? 2u : remaining;

                    BleFrame chunk{};
                    chunk.len = static_cast<uint8_t>(4u + 6u * chunkCount);
                    chunk.data[0] = PKT_BLOCK_STEPS;
                    chunk.data[1] = seqLo;
                    chunk.data[2] = start;
                    chunk.data[3] = chunkCount;

                    for (uint8_t i = 0; i < chunkCount; ++i)
                    {
                        const size_t off = 4u + static_cast<size_t>(i) * 6u;
                        writeU16LE(chunk.data, off,     u16Clamp(res.block_start.step_contact_time_ms[start + i], 1.0f));
                        writeS16LE(chunk.data, off + 2, s16Clamp(res.block_start.step_pitch_deg[start + i], 10.0f));
                        writeU16LE(chunk.data, off + 4, u16Clamp(res.block_start.step_stride_rate_hz[start + i], 100.0f));
                    }
                    pushFrame(outFrames, maxFrames, frameCount, chunk);
                }
                break;
            }

            default:
                break;
        }

        // 0x60 Gate Splits (Sprint or Block Start whenever gates.count > 0)
        if ((res.mode == vbt::ActivityMode::SprintContact || res.mode == vbt::ActivityMode::BlockStart) &&
            res.gates.count > 0)
        {
            const uint8_t gateCount = (res.gates.count < vbt::GateSplitMetrics::MAX_GATES)
                ? res.gates.count
                : vbt::GateSplitMetrics::MAX_GATES;
            const uint8_t splitCount = (gateCount > 1u) ? static_cast<uint8_t>(gateCount - 1u) : 0u;

            BleFrame gates{};
            gates.len = static_cast<uint8_t>(7u + 2u * splitCount);
            gates.data[0] = PKT_GATE_SPLITS;
            gates.data[1] = seqLo;
            gates.data[2] = gateCount;
            writeU32LE(gates.data, 3, u32Clamp(res.gates.total_seconds, 1000.0f));
            for (uint8_t i = 0; i < splitCount; ++i)
            {
                writeU16LE(gates.data, 7u + static_cast<size_t>(i) * 2u, u16Clamp(res.gates.split_seconds[i], 1000.0f));
            }
            pushFrame(outFrames, maxFrames, frameCount, gates);
        }

        // 0x7F Result Commit (ALWAYS final frame)
        BleFrame commit{};
        commit.len = 5;
        commit.data[0] = PKT_RESULT_COMMIT;
        commit.data[1] = seqLo;
        commit.data[2] = static_cast<uint8_t>(res.mode);
        writeU16LE(commit.data, 3, setNum);
        pushFrame(outFrames, maxFrames, frameCount, commit);

        return frameCount;
    }
}
