#include "ble/BleProtocol.h"

#include <cmath>
#include <limits>

namespace vbt::ble
{
    namespace
    {
        // Fixed-point decimal scales (Garmin watch divides by the same factor to recover floats).
        constexpr float SCALE_INT        = 1.0f;    // Whole units (e.g., ms)
        constexpr float SCALE_1_DECIMAL  = 10.0f;   // Tenths (e.g., cm, %, degrees)
        constexpr float SCALE_2_DECIMALS = 100.0f;  // Hundredths (e.g., Hz, RSI, m/s^2)
        constexpr float SCALE_3_DECIMALS = 1000.0f; // Thousandths (e.g., m/s, meters, seconds -> ms)

        constexpr uint64_t US_PER_MS            = 1000ull;
        constexpr uint8_t  RESERVED_BYTE        = 0u;
        constexpr uint8_t  MAX_BATTERY_PCT      = 100u;
        constexpr uint8_t  BARBELL_REPS_PER_PKT = 3u; // 4-byte header + 3 * 4 bytes = 16 B (<= 20 B MTU)
        constexpr uint8_t  HURDLE_HOPS_PER_PKT  = 3u; // 4-byte header + 3 * 4 bytes = 16 B (<= 20 B MTU)
        constexpr uint8_t  BLOCK_STEPS_PER_PKT  = 2u; // 4-byte header + 2 * 6 bytes = 16 B (<= 20 B MTU)

        struct PacketBuilder;
        struct FrameWriter;

        template <typename OutType, typename InType> OutType clampInt(InType v);
        template <typename OutType> OutType clampScaled(float val, float scale);
        uint8_t clampCount(uint32_t count, uint32_t maxCount);
        template <typename OutType> OutType durationMs(uint64_t startUs, uint64_t endUs);

        void encodeBarbellFrames(const vbt::RepMetrics& rep, FrameWriter& out);
        void encodeJumpFrames(const vbt::JumpMetrics& jump, FrameWriter& out);
        void encodeHurdleFrames(const vbt::HurdleContactMetrics& hurdle, FrameWriter& out);
        void encodeSprintFrames(const vbt::SprintContactMetrics& sprint, FrameWriter& out);
        void encodeBlockStartFrames(const vbt::BlockStartMetrics& blockStart, FrameWriter& out);
        void encodeGateSplitFrame(const vbt::GateSplitMetrics& gates, FrameWriter& out);
        void encodeCommitFrame(vbt::ActivityMode mode, FrameWriter& out);

        // Appends little-endian fields into a <= 20-byte BleFrame, tracking frame.len automatically.
        struct PacketBuilder
        {
            BleFrame frame{};

            PacketBuilder() = default;
            PacketBuilder(uint8_t packetType, uint8_t seqLo) { u8(packetType); u8(seqLo); }

            void u8(uint8_t v) { if (frame.len < MAX_PAYLOAD_BYTES) frame.data[frame.len++] = v; }
            void u16(uint16_t v) { u8(static_cast<uint8_t>(v & 0xFFu)); u8(static_cast<uint8_t>((v >> 8) & 0xFFu)); }
            void s16(int16_t v) { u16(static_cast<uint16_t>(v)); }
            void u32(uint32_t v)
            {
                u8(static_cast<uint8_t>(v & 0xFFu));
                u8(static_cast<uint8_t>((v >> 8) & 0xFFu));
                u8(static_cast<uint8_t>((v >> 16) & 0xFFu));
                u8(static_cast<uint8_t>((v >> 24) & 0xFFu));
            }

            void scaledU16(float val, float scale) { u16(u16Clamp(val, scale)); }
            void scaledS16(float val, float scale) { s16(s16Clamp(val, scale)); }
            void scaledU32(float val, float scale) { u32(u32Clamp(val, scale)); }
        };

        struct FrameWriter
        {
            BleFrame* frames{nullptr};
            size_t maxFrames{0};
            size_t count{0};
            uint8_t seqLo{0};
            uint16_t setNum{0};

            bool push(const BleFrame& frame)
            {
                if (frames == nullptr || count >= maxFrames) return false;
                frames[count++] = frame;
                return true;
            }
        };
    }

    // ==================== Public API ====================

    uint16_t u16Clamp(float val, float scale) { return clampScaled<uint16_t>(val, scale); }
    int16_t  s16Clamp(float val, float scale) { return clampScaled<int16_t>(val, scale); }
    uint32_t u32Clamp(float val, float scale) { return clampScaled<uint32_t>(val, scale); }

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
        uint8_t flags = 0;
        if (status.effort_in_progress) flags |= STATUS_FLAG_EFFORT_IN_PROGRESS;
        if (status.wifi_running)       flags |= STATUS_FLAG_WIFI_RUNNING;
        if (status.gates_running)      flags |= STATUS_FLAG_GATES_RUNNING;
        if (status.result_valid)       flags |= STATUS_FLAG_RESULT_VALID;

        PacketBuilder pkt;
        pkt.u8(PROTOCOL_VERSION);
        pkt.u8(static_cast<uint8_t>(status.session_state));
        pkt.u8(static_cast<uint8_t>(status.activity_mode));
        pkt.u8(flags);
        pkt.u16(status.set_number);
        pkt.u8(status.live_gates);
        pkt.u8((status.battery_pct <= MAX_BATTERY_PCT) ? status.battery_pct : BATTERY_UNAVAILABLE);
        pkt.u8(status.live_count);
        pkt.u8(RESERVED_BYTE);
        pkt.u16(status.result_seq);
        return pkt.frame;
    }

    size_t encodeResultFrames(const vbt::ActivityOutput& res, uint16_t resultSeq, BleFrame* outFrames, size_t maxFrames)
    {
        if (outFrames == nullptr || maxFrames == 0) return 0;

        FrameWriter out{outFrames, maxFrames, 0, static_cast<uint8_t>(resultSeq & 0xFFu), clampInt<uint16_t>(res.set_number)};

        switch (res.mode)
        {
            case vbt::ActivityMode::BarbellVbt:    encodeBarbellFrames(res.rep, out); break;
            case vbt::ActivityMode::StandingJump:  encodeJumpFrames(res.jump, out); break;
            case vbt::ActivityMode::HurdleContact: encodeHurdleFrames(res.hurdle, out); break;
            case vbt::ActivityMode::SprintContact: encodeSprintFrames(res.sprint, out); break;
            case vbt::ActivityMode::BlockStart:    encodeBlockStartFrames(res.block_start, out); break;
            default:                               break;
        }

        if ((res.mode == vbt::ActivityMode::SprintContact || res.mode == vbt::ActivityMode::BlockStart) && res.gates.count > 0)
        {
            encodeGateSplitFrame(res.gates, out);
        }

        encodeCommitFrame(res.mode, out);
        return out.count;
    }

    // ==================== Internal Helpers ====================

    namespace
    {
        template <typename OutType, typename InType>
        OutType clampInt(InType v)
        {
            return (v > std::numeric_limits<OutType>::max()) ? std::numeric_limits<OutType>::max() : static_cast<OutType>(v);
        }

        template <typename OutType>
        OutType clampScaled(float val, float scale)
        {
            if (!std::isfinite(val) || !std::isfinite(scale)) return 0;
            const double scaled = static_cast<double>(val) * static_cast<double>(scale);
            if (scaled <= static_cast<double>(std::numeric_limits<OutType>::min())) return std::numeric_limits<OutType>::min();
            if (scaled >= static_cast<double>(std::numeric_limits<OutType>::max())) return std::numeric_limits<OutType>::max();
            return static_cast<OutType>(std::llround(scaled));
        }

        uint8_t clampCount(uint32_t count, uint32_t maxCount)
        {
            return (count < maxCount) ? static_cast<uint8_t>(count) : static_cast<uint8_t>(maxCount);
        }

        template <typename OutType>
        OutType durationMs(uint64_t startUs, uint64_t endUs)
        {
            return (endUs > startUs) ? clampInt<OutType>((endUs - startUs) / US_PER_MS) : 0;
        }

        void encodeBarbellFrames(const vbt::RepMetrics& rep, FrameWriter& out)
        {
            const uint8_t repCount = clampCount(rep.rep_number, vbt::RepMetrics::MAX_SET_REPS);

            // 0x10 Barbell Summary (20 bytes)
            PacketBuilder sum(PKT_BARBELL_SUMMARY, out.seqLo);
            sum.u8(RESERVED_BYTE);
            sum.u16(out.setNum);
            sum.u8(repCount);
            sum.scaledU16(rep.best_mean_velocity_mps, SCALE_3_DECIMALS);
            sum.scaledU16(rep.set_mean_velocity_mps, SCALE_3_DECIMALS);
            sum.scaledU16(rep.peak_concentric_velocity_mps, SCALE_3_DECIMALS);
            sum.scaledU16(rep.peak_concentric_accel_mps2, SCALE_2_DECIMALS);
            sum.scaledU16(rep.velocity_loss_percent, SCALE_1_DECIMAL);
            sum.scaledU16(rep.range_of_motion_m, SCALE_3_DECIMALS);
            sum.u16(durationMs<uint16_t>(rep.concentric_start_us, rep.concentric_end_us));
            out.push(sum.frame);

            // 0x11 Barbell Extra (5 bytes)
            PacketBuilder extra(PKT_BARBELL_EXTRA, out.seqLo);
            extra.u8(RESERVED_BYTE);
            extra.u16(durationMs<uint16_t>(rep.start_timestamp_us, rep.concentric_start_us));
            out.push(extra.frame);

            // 0x12 Barbell Rep Chunks (up to BARBELL_REPS_PER_PKT reps per frame)
            for (uint8_t start = 0; start < repCount; start = static_cast<uint8_t>(start + BARBELL_REPS_PER_PKT))
            {
                const uint8_t chunkCount = clampCount(repCount - start, BARBELL_REPS_PER_PKT);
                PacketBuilder chunk(PKT_BARBELL_REPS, out.seqLo);
                chunk.u8(start);
                chunk.u8(chunkCount);
                for (uint8_t i = 0; i < chunkCount; ++i)
                {
                    chunk.scaledU16(rep.rep_mean_velocity_mps[start + i], SCALE_3_DECIMALS);
                    chunk.scaledU16(rep.rep_peak_velocity_mps[start + i], SCALE_3_DECIMALS);
                }
                out.push(chunk.frame);
            }
        }

        void encodeJumpFrames(const vbt::JumpMetrics& jump, FrameWriter& out)
        {
            const uint8_t jumpCount = clampCount(jump.jump_number, vbt::JumpMetrics::MAX_SET_JUMPS);

            // 0x20 Jump Summary (16 bytes)
            PacketBuilder sum(PKT_JUMP_SUMMARY, out.seqLo);
            sum.u8(RESERVED_BYTE);
            sum.u16(out.setNum);
            sum.u8(jumpCount);
            sum.scaledU16(jump.best_jump_height_cm, SCALE_1_DECIMAL);
            sum.scaledU16(jump.mean_jump_height_cm, SCALE_1_DECIMAL);
            sum.scaledU16(jump.flight_time_ms, SCALE_INT);
            sum.scaledU16(jump.takeoff_velocity_mps, SCALE_3_DECIMALS);
            sum.scaledU16(jump.peak_velocity_mps, SCALE_3_DECIMALS);
            out.push(sum.frame);

            // 0x21 Jump Heights List (all jumps fit in one <= 16-byte frame)
            if (jumpCount > 0)
            {
                PacketBuilder list(PKT_JUMP_LIST, out.seqLo);
                list.u8(0); // start index
                list.u8(jumpCount);
                for (uint8_t i = 0; i < jumpCount; ++i)
                {
                    list.scaledU16(jump.jump_heights_cm[i], SCALE_1_DECIMAL);
                }
                out.push(list.frame);
            }
        }

        void encodeHurdleFrames(const vbt::HurdleContactMetrics& hurdle, FrameWriter& out)
        {
            const uint8_t hopCount = clampCount(hurdle.contact_number, vbt::HurdleContactMetrics::MAX_SET_HURDLES);

            // 0x30 Hurdle Summary (19 bytes)
            PacketBuilder sum(PKT_HURDLE_SUMMARY, out.seqLo);
            sum.u8(RESERVED_BYTE);
            sum.u16(out.setNum);
            sum.u8(hopCount);
            sum.u8(hurdle.valid ? 1u : 0u);
            sum.scaledU16(hurdle.best_rsi, SCALE_2_DECIMALS);
            sum.scaledU16(hurdle.mean_rsi, SCALE_2_DECIMALS);
            sum.scaledU16(hurdle.min_contact_time_ms, SCALE_INT);
            sum.scaledU16(hurdle.mean_contact_time_ms, SCALE_INT);
            sum.scaledU16(hurdle.jump_height_cm, SCALE_1_DECIMAL);
            sum.scaledU16(hurdle.flight_time_ms, SCALE_INT);
            out.push(sum.frame);

            // 0x31 Hurdle Hops Chunks (up to HURDLE_HOPS_PER_PKT hops per frame)
            for (uint8_t start = 0; start < hopCount; start = static_cast<uint8_t>(start + HURDLE_HOPS_PER_PKT))
            {
                const uint8_t chunkCount = clampCount(hopCount - start, HURDLE_HOPS_PER_PKT);
                PacketBuilder chunk(PKT_HURDLE_HOPS, out.seqLo);
                chunk.u8(start);
                chunk.u8(chunkCount);
                for (uint8_t i = 0; i < chunkCount; ++i)
                {
                    chunk.scaledU16(hurdle.hop_contact_time_ms[start + i], SCALE_INT);
                    chunk.scaledU16(hurdle.hop_rsi[start + i], SCALE_2_DECIMALS);
                }
                out.push(chunk.frame);
            }
        }

        void encodeSprintFrames(const vbt::SprintContactMetrics& sprint, FrameWriter& out)
        {
            uint8_t sprintFlags = 0;
            if (sprint.valid)              sprintFlags |= SPRINT_FLAG_VALID;
            if (sprint.started_from_still) sprintFlags |= SPRINT_FLAG_STARTED_FROM_STILL;

            // 0x40 Sprint Summary (20 bytes)
            PacketBuilder sum(PKT_SPRINT_SUMMARY, out.seqLo);
            sum.u8(RESERVED_BYTE);
            sum.u16(out.setNum);
            sum.u16(clampInt<uint16_t>(sprint.step_count));
            sum.u8(sprintFlags);
            sum.scaledU16(sprint.mean_contact_time_ms, SCALE_INT);
            sum.scaledU16(sprint.min_contact_time_ms, SCALE_INT);
            sum.scaledU16(sprint.mean_flight_time_ms, SCALE_INT);
            sum.scaledU16(sprint.step_frequency_hz, SCALE_2_DECIMALS);
            sum.scaledU16(sprint.odd_even_asymmetry_percent, SCALE_1_DECIMAL);
            sum.scaledS16(sprint.contact_drift_ms, SCALE_1_DECIMAL);
            out.push(sum.frame);

            // 0x41 Sprint Extra (9 bytes)
            PacketBuilder extra(PKT_SPRINT_EXTRA, out.seqLo);
            extra.u8(RESERVED_BYTE);
            extra.scaledU16(sprint.last_contact_time_ms, SCALE_INT);
            extra.u32(durationMs<uint32_t>(sprint.sprint_start_timestamp_us, sprint.sprint_end_timestamp_us));
            out.push(extra.frame);
        }

        void encodeBlockStartFrames(const vbt::BlockStartMetrics& blockStart, FrameWriter& out)
        {
            const uint8_t stepCount = clampCount(blockStart.step_count, vbt::BlockStartMetrics::MAX_BLOCK_STEPS);

            // 0x50 Block Start Summary (13 bytes)
            PacketBuilder sum(PKT_BLOCK_SUMMARY, out.seqLo);
            sum.u8(RESERVED_BYTE);
            sum.u16(out.setNum);
            sum.u8(stepCount);
            sum.u8(blockStart.valid ? 1u : 0u);
            sum.scaledU16(blockStart.peak_drive_accel_mps2, SCALE_2_DECIMALS);
            sum.scaledS16(blockStart.set_pitch_deg, SCALE_1_DECIMAL);
            sum.scaledU16(blockStart.stride_rate_hz, SCALE_2_DECIMALS);
            out.push(sum.frame);

            // 0x51 Block Steps Chunks (up to BLOCK_STEPS_PER_PKT steps per frame)
            for (uint8_t start = 0; start < stepCount; start = static_cast<uint8_t>(start + BLOCK_STEPS_PER_PKT))
            {
                const uint8_t chunkCount = clampCount(stepCount - start, BLOCK_STEPS_PER_PKT);
                PacketBuilder chunk(PKT_BLOCK_STEPS, out.seqLo);
                chunk.u8(start);
                chunk.u8(chunkCount);
                for (uint8_t i = 0; i < chunkCount; ++i)
                {
                    chunk.scaledU16(blockStart.step_contact_time_ms[start + i], SCALE_INT);
                    chunk.scaledS16(blockStart.step_pitch_deg[start + i], SCALE_1_DECIMAL);
                    chunk.scaledU16(blockStart.step_stride_rate_hz[start + i], SCALE_2_DECIMALS);
                }
                out.push(chunk.frame);
            }
        }

        void encodeGateSplitFrame(const vbt::GateSplitMetrics& gates, FrameWriter& out)
        {
            const uint8_t gateCount = clampCount(gates.count, vbt::GateSplitMetrics::MAX_GATES);
            const uint8_t splitCount = (gateCount > 1u) ? static_cast<uint8_t>(gateCount - 1u) : 0u;

            // 0x60 Gate Splits (total time in ms + each inter-gate split in ms)
            PacketBuilder pkt(PKT_GATE_SPLITS, out.seqLo);
            pkt.u8(gateCount);
            pkt.scaledU32(gates.total_seconds, SCALE_3_DECIMALS);
            for (uint8_t i = 0; i < splitCount; ++i)
            {
                pkt.scaledU16(gates.split_seconds[i], SCALE_3_DECIMALS);
            }
            out.push(pkt.frame);
        }

        void encodeCommitFrame(vbt::ActivityMode mode, FrameWriter& out)
        {
            // 0x7F Result Commit (ALWAYS final frame)
            PacketBuilder commit(PKT_RESULT_COMMIT, out.seqLo);
            commit.u8(static_cast<uint8_t>(mode));
            commit.u16(out.setNum);
            out.push(commit.frame);
        }
    }
}
