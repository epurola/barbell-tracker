#include <unity.h>
#include <cmath>
#include <cstdint>
#include <cstring>

#ifdef ARDUINO
#include <Arduino.h>
#endif

#include "ble/BleProtocol.h"
// test_build_src = no in platformio.ini, so pull in pure C++ codec directly for standalone test builds.
#include "../../src/ble/BleCodec.cpp"

using namespace vbt;
using namespace vbt::ble;

namespace
{
    uint16_t readU16LE(const uint8_t* p, size_t off)
    {
        return static_cast<uint16_t>(p[off]) |
               static_cast<uint16_t>(static_cast<uint16_t>(p[off + 1]) << 8);
    }

    int16_t readS16LE(const uint8_t* p, size_t off)
    {
        return static_cast<int16_t>(readU16LE(p, off));
    }

    uint32_t readU32LE(const uint8_t* p, size_t off)
    {
        return static_cast<uint32_t>(p[off]) |
               (static_cast<uint32_t>(p[off + 1]) << 8) |
               (static_cast<uint32_t>(p[off + 2]) << 16) |
               (static_cast<uint32_t>(p[off + 3]) << 24);
    }

    void assertBurstInvariants(const BleFrame* frames, size_t count, uint8_t expectedSeqLo, ActivityMode expectedMode, uint16_t expectedSet)
    {
        TEST_ASSERT_GREATER_THAN_UINT32(0, static_cast<uint32_t>(count));
        for (size_t i = 0; i < count; ++i)
        {
            TEST_ASSERT_LESS_OR_EQUAL_UINT8(MAX_PAYLOAD_BYTES, frames[i].len);
            TEST_ASSERT_GREATER_OR_EQUAL_UINT8(3, frames[i].len);
            TEST_ASSERT_EQUAL_UINT8(expectedSeqLo, frames[i].data[1]);
        }

        const BleFrame& commit = frames[count - 1];
        TEST_ASSERT_EQUAL_UINT8(5, commit.len);
        TEST_ASSERT_EQUAL_UINT8(PKT_RESULT_COMMIT, commit.data[0]);
        TEST_ASSERT_EQUAL_UINT8(expectedSeqLo, commit.data[1]);
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(expectedMode), commit.data[2]);
        TEST_ASSERT_EQUAL_UINT16(expectedSet, readU16LE(commit.data, 3));
    }
}

void setUp() {}
void tearDown() {}

void test_status_frame_exact_layout_and_flags()
{
    BleStatusSnapshot snap{};
    snap.session_state      = SessionState::Recording;
    snap.activity_mode      = ActivityMode::SprintContact;
    snap.effort_in_progress = true;
    snap.wifi_running       = true;
    snap.gates_running      = true;
    snap.result_valid       = false;
    snap.set_number         = 0x0104;
    snap.live_gates         = 2;
    snap.battery_pct        = 87;
    snap.live_count         = 14;
    snap.result_seq         = 0x0239;

    const BleFrame f = encodeStatusFrame(snap);
    TEST_ASSERT_EQUAL_UINT8(STATUS_PAYLOAD_BYTES, f.len);
    TEST_ASSERT_EQUAL_UINT8(PROTOCOL_VERSION, f.data[0]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(SessionState::Recording), f.data[1]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ActivityMode::SprintContact), f.data[2]);
    TEST_ASSERT_EQUAL_UINT8(
        STATUS_FLAG_EFFORT_IN_PROGRESS | STATUS_FLAG_WIFI_RUNNING | STATUS_FLAG_GATES_RUNNING,
        f.data[3]);
    TEST_ASSERT_EQUAL_UINT16(0x0104, readU16LE(f.data, 4));
    TEST_ASSERT_EQUAL_UINT8(2, f.data[6]);
    TEST_ASSERT_EQUAL_UINT8(87, f.data[7]);
    TEST_ASSERT_EQUAL_UINT8(14, f.data[8]);
    TEST_ASSERT_EQUAL_UINT8(0, f.data[9]);
    TEST_ASSERT_EQUAL_UINT16(0x0239, readU16LE(f.data, 10));

    // Verify battery > 100 maps to BATTERY_UNAVAILABLE (255) and result_valid sets bit 3.
    snap.battery_pct  = 150;
    snap.result_valid = true;
    const BleFrame f2 = encodeStatusFrame(snap);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_UNAVAILABLE, f2.data[7]);
    TEST_ASSERT_TRUE((f2.data[3] & STATUS_FLAG_RESULT_VALID) != 0);
}

void test_clamp_helpers_bounds_and_nan()
{
    TEST_ASSERT_EQUAL_UINT16(0, u16Clamp(-5.0f, 100.0f));
    TEST_ASSERT_EQUAL_UINT16(65535, u16Clamp(1000.0f, 100.0f));
    TEST_ASSERT_EQUAL_UINT16(0, u16Clamp(NAN, 100.0f));
    TEST_ASSERT_EQUAL_UINT16(1235, u16Clamp(1.2346f, 1000.0f));

    TEST_ASSERT_EQUAL_INT16(-124, s16Clamp(-12.4f, 10.0f));
    TEST_ASSERT_EQUAL_INT16(-32768, s16Clamp(-5000.0f, 10.0f));
    TEST_ASSERT_EQUAL_INT16(32767, s16Clamp(5000.0f, 10.0f));
    TEST_ASSERT_EQUAL_INT16(0, s16Clamp(NAN, 10.0f));

    TEST_ASSERT_EQUAL_UINT32(0, u32Clamp(-1.0f, 1000.0f));
    TEST_ASSERT_EQUAL_UINT32(6842, u32Clamp(6.842f, 1000.0f));
}

void test_barbell_result_frames_and_rom_scaling()
{
    ActivityOutput res{};
    res.mode       = ActivityMode::BarbellVbt;
    res.set_number = 3;
    res.rep.valid                        = true;
    res.rep.rep_number                   = 7;
    res.rep.best_mean_velocity_mps       = 0.945f;
    res.rep.set_mean_velocity_mps        = 0.872f;
    res.rep.peak_concentric_velocity_mps = 1.621f;
    res.rep.peak_concentric_accel_mps2   = 18.45f;
    res.rep.velocity_loss_percent        = 11.3f;
    res.rep.range_of_motion_m            = 0.654f; // Must encode as 654 mm (watch divides by 10 -> 65.4 cm)
    res.rep.start_timestamp_us           = 1000000ull;
    res.rep.concentric_start_us          = 2150000ull; // ecc = 1150 ms
    res.rep.concentric_end_us            = 2830000ull; // conc = 680 ms

    for (uint32_t i = 0; i < 7; ++i)
    {
        res.rep.rep_mean_velocity_mps[i] = 0.95f - 0.02f * static_cast<float>(i);
        res.rep.rep_peak_velocity_mps[i] = 1.60f - 0.03f * static_cast<float>(i);
    }

    BleFrame frames[MAX_RESULT_FRAMES]{};
    const uint16_t seq = 0x012A;
    const size_t n = encodeResultFrames(res, seq, frames, MAX_RESULT_FRAMES);

    // 0x10 + 0x11 + 3x 0x12 (3+3+1 reps) + 0x7F = 6 frames
    TEST_ASSERT_EQUAL_UINT32(6, static_cast<uint32_t>(n));
    assertBurstInvariants(frames, n, 0x2A, ActivityMode::BarbellVbt, 3);

    // 0x10 Barbell Summary
    TEST_ASSERT_EQUAL_UINT8(20, frames[0].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_BARBELL_SUMMARY, frames[0].data[0]);
    TEST_ASSERT_EQUAL_UINT16(3, readU16LE(frames[0].data, 3));
    TEST_ASSERT_EQUAL_UINT8(7, frames[0].data[5]);
    TEST_ASSERT_EQUAL_UINT16(945, readU16LE(frames[0].data, 6));
    TEST_ASSERT_EQUAL_UINT16(872, readU16LE(frames[0].data, 8));
    TEST_ASSERT_EQUAL_UINT16(1621, readU16LE(frames[0].data, 10));
    TEST_ASSERT_EQUAL_UINT16(1845, readU16LE(frames[0].data, 12));
    TEST_ASSERT_EQUAL_UINT16(113, readU16LE(frames[0].data, 14));
    TEST_ASSERT_EQUAL_UINT16(654, readU16LE(frames[0].data, 16));
    TEST_ASSERT_EQUAL_UINT16(680, readU16LE(frames[0].data, 18));

    // 0x11 Barbell Extra
    TEST_ASSERT_EQUAL_UINT8(5, frames[1].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_BARBELL_EXTRA, frames[1].data[0]);
    TEST_ASSERT_EQUAL_UINT16(1150, readU16LE(frames[1].data, 3));

    // 0x12 Rep chunks: start_idx 0 (3), 3 (3), 6 (1)
    TEST_ASSERT_EQUAL_UINT8(16, frames[2].len);
    TEST_ASSERT_EQUAL_UINT8(0, frames[2].data[2]);
    TEST_ASSERT_EQUAL_UINT8(3, frames[2].data[3]);
    TEST_ASSERT_EQUAL_UINT16(950, readU16LE(frames[2].data, 4));
    TEST_ASSERT_EQUAL_UINT16(1600, readU16LE(frames[2].data, 6));

    TEST_ASSERT_EQUAL_UINT8(16, frames[3].len);
    TEST_ASSERT_EQUAL_UINT8(3, frames[3].data[2]);
    TEST_ASSERT_EQUAL_UINT8(3, frames[3].data[3]);

    TEST_ASSERT_EQUAL_UINT8(8, frames[4].len);
    TEST_ASSERT_EQUAL_UINT8(6, frames[4].data[2]);
    TEST_ASSERT_EQUAL_UINT8(1, frames[4].data[3]);
    TEST_ASSERT_EQUAL_UINT16(830, readU16LE(frames[4].data, 4));
    TEST_ASSERT_EQUAL_UINT16(1420, readU16LE(frames[4].data, 6));
}

void test_standing_jump_result_frames()
{
    ActivityOutput res{};
    res.mode       = ActivityMode::StandingJump;
    res.set_number = 2;
    res.jump.valid                = true;
    res.jump.jump_number          = 6;
    res.jump.best_jump_height_cm  = 52.4f;
    res.jump.mean_jump_height_cm  = 49.8f;
    res.jump.flight_time_ms       = 654.0f;
    res.jump.takeoff_velocity_mps = 3.210f;
    res.jump.peak_velocity_mps    = 3.450f;
    for (uint32_t i = 0; i < 6; ++i)
    {
        res.jump.jump_heights_cm[i] = 47.0f + static_cast<float>(i);
    }

    BleFrame frames[MAX_RESULT_FRAMES]{};
    const size_t n = encodeResultFrames(res, 7, frames, MAX_RESULT_FRAMES);

    // 0x20 + 0x21 + 0x7F = 3 frames
    TEST_ASSERT_EQUAL_UINT32(3, static_cast<uint32_t>(n));
    assertBurstInvariants(frames, n, 7, ActivityMode::StandingJump, 2);

    TEST_ASSERT_EQUAL_UINT8(16, frames[0].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_JUMP_SUMMARY, frames[0].data[0]);
    TEST_ASSERT_EQUAL_UINT8(6, frames[0].data[5]);
    TEST_ASSERT_EQUAL_UINT16(524, readU16LE(frames[0].data, 6));
    TEST_ASSERT_EQUAL_UINT16(498, readU16LE(frames[0].data, 8));
    TEST_ASSERT_EQUAL_UINT16(654, readU16LE(frames[0].data, 10));
    TEST_ASSERT_EQUAL_UINT16(3210, readU16LE(frames[0].data, 12));
    TEST_ASSERT_EQUAL_UINT16(3450, readU16LE(frames[0].data, 14));

    TEST_ASSERT_EQUAL_UINT8(16, frames[1].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_JUMP_LIST, frames[1].data[0]);
    TEST_ASSERT_EQUAL_UINT8(6, frames[1].data[3]);
    TEST_ASSERT_EQUAL_UINT16(470, readU16LE(frames[1].data, 4));
    TEST_ASSERT_EQUAL_UINT16(520, readU16LE(frames[1].data, 14));
}

void test_hurdle_hops_result_frames()
{
    ActivityOutput res{};
    res.mode       = ActivityMode::HurdleContact;
    res.set_number = 1;
    res.hurdle.valid                = true;
    res.hurdle.contact_number       = 4;
    res.hurdle.best_rsi             = 2.85f;
    res.hurdle.mean_rsi             = 2.61f;
    res.hurdle.min_contact_time_ms  = 152.0f;
    res.hurdle.mean_contact_time_ms = 161.0f;
    res.hurdle.jump_height_cm       = 43.2f;
    res.hurdle.flight_time_ms       = 593.0f;
    for (uint32_t i = 0; i < 4; ++i)
    {
        res.hurdle.hop_contact_time_ms[i] = 152.0f + static_cast<float>(i) * 5.0f;
        res.hurdle.hop_rsi[i]             = 2.85f - static_cast<float>(i) * 0.10f;
    }

    BleFrame frames[MAX_RESULT_FRAMES]{};
    const size_t n = encodeResultFrames(res, 11, frames, MAX_RESULT_FRAMES);

    // 0x30 + 2x 0x31 (3 + 1 hops) + 0x7F = 4 frames
    TEST_ASSERT_EQUAL_UINT32(4, static_cast<uint32_t>(n));
    assertBurstInvariants(frames, n, 11, ActivityMode::HurdleContact, 1);

    TEST_ASSERT_EQUAL_UINT8(19, frames[0].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_HURDLE_SUMMARY, frames[0].data[0]);
    TEST_ASSERT_EQUAL_UINT8(4, frames[0].data[5]);
    TEST_ASSERT_EQUAL_UINT8(1, frames[0].data[6]);
    TEST_ASSERT_EQUAL_UINT16(285, readU16LE(frames[0].data, 7));
    TEST_ASSERT_EQUAL_UINT16(261, readU16LE(frames[0].data, 9));
    TEST_ASSERT_EQUAL_UINT16(152, readU16LE(frames[0].data, 11));
    TEST_ASSERT_EQUAL_UINT16(161, readU16LE(frames[0].data, 13));
    TEST_ASSERT_EQUAL_UINT16(432, readU16LE(frames[0].data, 15));
    TEST_ASSERT_EQUAL_UINT16(593, readU16LE(frames[0].data, 17));

    TEST_ASSERT_EQUAL_UINT8(16, frames[1].len);
    TEST_ASSERT_EQUAL_UINT8(0, frames[1].data[2]);
    TEST_ASSERT_EQUAL_UINT8(3, frames[1].data[3]);
    TEST_ASSERT_EQUAL_UINT16(152, readU16LE(frames[1].data, 4));
    TEST_ASSERT_EQUAL_UINT16(285, readU16LE(frames[1].data, 6));

    TEST_ASSERT_EQUAL_UINT8(8, frames[2].len);
    TEST_ASSERT_EQUAL_UINT8(3, frames[2].data[2]);
    TEST_ASSERT_EQUAL_UINT8(1, frames[2].data[3]);
    TEST_ASSERT_EQUAL_UINT16(167, readU16LE(frames[2].data, 4));
    TEST_ASSERT_EQUAL_UINT16(255, readU16LE(frames[2].data, 6));
}

void test_sprint_result_frames_negative_drift_and_gates()
{
    ActivityOutput res{};
    res.mode       = ActivityMode::SprintContact;
    res.set_number = 4;
    res.sprint.valid                       = true;
    res.sprint.started_from_still          = true;
    res.sprint.step_count                  = 28;
    res.sprint.mean_contact_time_ms        = 112.0f;
    res.sprint.min_contact_time_ms         = 94.0f;
    res.sprint.mean_flight_time_ms         = 128.0f;
    res.sprint.step_frequency_hz           = 4.52f;
    res.sprint.odd_even_asymmetry_percent  = 2.3f;
    res.sprint.contact_drift_ms            = -14.6f; // signed negative!
    res.sprint.last_contact_time_ms        = 105.0f;
    res.sprint.sprint_start_timestamp_us   = 5000000ull;
    res.sprint.sprint_end_timestamp_us     = 11920000ull; // 6920 ms

    res.gates.count            = 3;
    res.gates.total_seconds    = 6.842f;
    res.gates.split_seconds[0] = 3.812f;
    res.gates.split_seconds[1] = 3.030f;

    BleFrame frames[MAX_RESULT_FRAMES]{};
    const size_t n = encodeResultFrames(res, 0x00F1, frames, MAX_RESULT_FRAMES);

    // 0x40 + 0x41 + 0x60 + 0x7F = 4 frames
    TEST_ASSERT_EQUAL_UINT32(4, static_cast<uint32_t>(n));
    assertBurstInvariants(frames, n, 0xF1, ActivityMode::SprintContact, 4);

    // 0x40 Sprint Summary
    TEST_ASSERT_EQUAL_UINT8(20, frames[0].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_SPRINT_SUMMARY, frames[0].data[0]);
    TEST_ASSERT_EQUAL_UINT16(28, readU16LE(frames[0].data, 5));
    TEST_ASSERT_EQUAL_UINT8(SPRINT_FLAG_VALID | SPRINT_FLAG_STARTED_FROM_STILL, frames[0].data[7]);
    TEST_ASSERT_EQUAL_UINT16(112, readU16LE(frames[0].data, 8));
    TEST_ASSERT_EQUAL_UINT16(94, readU16LE(frames[0].data, 10));
    TEST_ASSERT_EQUAL_UINT16(128, readU16LE(frames[0].data, 12));
    TEST_ASSERT_EQUAL_UINT16(452, readU16LE(frames[0].data, 14));
    TEST_ASSERT_EQUAL_UINT16(23, readU16LE(frames[0].data, 16));
    TEST_ASSERT_EQUAL_INT16(-146, readS16LE(frames[0].data, 18));

    // 0x41 Sprint Extra
    TEST_ASSERT_EQUAL_UINT8(9, frames[1].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_SPRINT_EXTRA, frames[1].data[0]);
    TEST_ASSERT_EQUAL_UINT16(105, readU16LE(frames[1].data, 3));
    TEST_ASSERT_EQUAL_UINT32(6920, readU32LE(frames[1].data, 5));

    // 0x60 Gate Splits
    TEST_ASSERT_EQUAL_UINT8(11, frames[2].len); // 7 + 2*(3-1)
    TEST_ASSERT_EQUAL_UINT8(PKT_GATE_SPLITS, frames[2].data[0]);
    TEST_ASSERT_EQUAL_UINT8(3, frames[2].data[2]);
    TEST_ASSERT_EQUAL_UINT32(6842, readU32LE(frames[2].data, 3));
    TEST_ASSERT_EQUAL_UINT16(3812, readU16LE(frames[2].data, 7));
    TEST_ASSERT_EQUAL_UINT16(3030, readU16LE(frames[2].data, 9));
}

void test_block_start_16_steps_negative_pitch_and_6_gates()
{
    ActivityOutput res{};
    res.mode       = ActivityMode::BlockStart;
    res.set_number = 5;
    res.block_start.valid                 = true;
    res.block_start.step_count            = 16;
    res.block_start.peak_drive_accel_mps2 = 24.75f;
    res.block_start.set_pitch_deg         = -4.5f; // signed negative!
    res.block_start.stride_rate_hz        = 4.68f;

    for (uint32_t i = 0; i < 16; ++i)
    {
        res.block_start.step_contact_time_ms[i] = 195.0f - static_cast<float>(i) * 4.0f;
        res.block_start.step_pitch_deg[i]       = (i == 0) ? -2.3f : (38.0f + static_cast<float>(i) * 1.5f);
        res.block_start.step_stride_rate_hz[i]  = 4.10f + static_cast<float>(i) * 0.05f;
    }

    res.gates.count         = 6;
    res.gates.total_seconds = 6.950f;
    for (uint8_t i = 0; i < 5; ++i)
    {
        res.gates.split_seconds[i] = 1.100f + 0.100f * static_cast<float>(i);
    }

    BleFrame frames[MAX_RESULT_FRAMES]{};
    const size_t n = encodeResultFrames(res, 0x0042, frames, MAX_RESULT_FRAMES);

    // 0x50 + 8x 0x51 + 0x60 + 0x7F = 11 frames
    TEST_ASSERT_EQUAL_UINT32(11, static_cast<uint32_t>(n));
    assertBurstInvariants(frames, n, 0x42, ActivityMode::BlockStart, 5);

    // 0x50 Block Summary
    TEST_ASSERT_EQUAL_UINT8(13, frames[0].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_BLOCK_SUMMARY, frames[0].data[0]);
    TEST_ASSERT_EQUAL_UINT8(16, frames[0].data[5]);
    TEST_ASSERT_EQUAL_UINT8(1, frames[0].data[6]);
    TEST_ASSERT_EQUAL_UINT16(2475, readU16LE(frames[0].data, 7));
    TEST_ASSERT_EQUAL_INT16(-45, readS16LE(frames[0].data, 9));
    TEST_ASSERT_EQUAL_UINT16(468, readU16LE(frames[0].data, 11));

    // First 0x51 chunk (steps 0..1)
    TEST_ASSERT_EQUAL_UINT8(16, frames[1].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_BLOCK_STEPS, frames[1].data[0]);
    TEST_ASSERT_EQUAL_UINT8(0, frames[1].data[2]);
    TEST_ASSERT_EQUAL_UINT8(2, frames[1].data[3]);
    TEST_ASSERT_EQUAL_UINT16(195, readU16LE(frames[1].data, 4));
    TEST_ASSERT_EQUAL_INT16(-23, readS16LE(frames[1].data, 6));
    TEST_ASSERT_EQUAL_UINT16(410, readU16LE(frames[1].data, 8));

    // Last 0x51 chunk (steps 14..15)
    TEST_ASSERT_EQUAL_UINT8(16, frames[8].len);
    TEST_ASSERT_EQUAL_UINT8(14, frames[8].data[2]);
    TEST_ASSERT_EQUAL_UINT8(2, frames[8].data[3]);

    // 0x60 Gate Splits (6 gates -> 7 + 10 = 17 bytes)
    TEST_ASSERT_EQUAL_UINT8(17, frames[9].len);
    TEST_ASSERT_EQUAL_UINT8(PKT_GATE_SPLITS, frames[9].data[0]);
    TEST_ASSERT_EQUAL_UINT8(6, frames[9].data[2]);
    TEST_ASSERT_EQUAL_UINT32(6950, readU32LE(frames[9].data, 3));
    TEST_ASSERT_EQUAL_UINT16(1100, readU16LE(frames[9].data, 7));
    TEST_ASSERT_EQUAL_UINT16(1500, readU16LE(frames[9].data, 15));
}

static void runAllTests()
{
    UNITY_BEGIN();
    RUN_TEST(test_status_frame_exact_layout_and_flags);
    RUN_TEST(test_clamp_helpers_bounds_and_nan);
    RUN_TEST(test_barbell_result_frames_and_rom_scaling);
    RUN_TEST(test_standing_jump_result_frames);
    RUN_TEST(test_hurdle_hops_result_frames);
    RUN_TEST(test_sprint_result_frames_negative_drift_and_gates);
    RUN_TEST(test_block_start_16_steps_negative_pitch_and_6_gates);
    UNITY_END();
}

#ifdef ARDUINO
void setup()
{
    delay(2000);
    runAllTests();
}

void loop() {}
#else
int main()
{
    runAllTests();
    return 0;
}
#endif
