#pragma once

#include <cstddef>
#include <cstdint>

#include "contracts/ModeTypes.h"

namespace vbt::ble
{
    constexpr const char* DEVICE_NAME      = "VBT-Tracker";
    constexpr const char* SERVICE_UUID     = "76627400-1147-4a9c-9b2a-8f3c6d4e0001";
    constexpr const char* CMD_CHAR_UUID    = "76627400-1147-4a9c-9b2a-8f3c6d4e0002";
    constexpr const char* STATUS_CHAR_UUID = "76627400-1147-4a9c-9b2a-8f3c6d4e0003";
    constexpr const char* RESULT_CHAR_UUID = "76627400-1147-4a9c-9b2a-8f3c6d4e0004";

    constexpr uint8_t PROTOCOL_VERSION    = 1;
    constexpr size_t MAX_PAYLOAD_BYTES    = 20;
    constexpr size_t STATUS_PAYLOAD_BYTES = 12;
    constexpr size_t CMD_PAYLOAD_BYTES    = 2;
    constexpr uint8_t BATTERY_UNAVAILABLE = 255;
    constexpr size_t MAX_RESULT_FRAMES    = 16;

    // Command Characteristic (...0002) command IDs
    constexpr uint8_t CMD_START_SESSION = 0x01;
    constexpr uint8_t CMD_STOP_SESSION  = 0x02;
    constexpr uint8_t CMD_NEXT_SET      = 0x03;
    constexpr uint8_t CMD_MODE_SELECT   = 0x04;
    constexpr uint8_t CMD_SYNC_STATUS   = 0x05;
    constexpr uint8_t CMD_TOGGLE_WIFI   = 0x06;

    // Status Characteristic (...0003) flags bitmask
    constexpr uint8_t STATUS_FLAG_EFFORT_IN_PROGRESS = 0x01;
    constexpr uint8_t STATUS_FLAG_WIFI_RUNNING       = 0x02;
    constexpr uint8_t STATUS_FLAG_GATES_RUNNING      = 0x04;
    constexpr uint8_t STATUS_FLAG_RESULT_VALID       = 0x08;

    // Sprint Summary (0x40) sprint_flags bitmask
    constexpr uint8_t SPRINT_FLAG_VALID              = 0x01;
    constexpr uint8_t SPRINT_FLAG_STARTED_FROM_STILL = 0x02;

    // Result Stream Characteristic (...0004) packet types
    constexpr uint8_t PKT_BARBELL_SUMMARY = 0x10;
    constexpr uint8_t PKT_BARBELL_EXTRA   = 0x11;
    constexpr uint8_t PKT_BARBELL_REPS    = 0x12;
    constexpr uint8_t PKT_JUMP_SUMMARY    = 0x20;
    constexpr uint8_t PKT_JUMP_LIST       = 0x21;
    constexpr uint8_t PKT_HURDLE_SUMMARY  = 0x30;
    constexpr uint8_t PKT_HURDLE_HOPS     = 0x31;
    constexpr uint8_t PKT_SPRINT_SUMMARY  = 0x40;
    constexpr uint8_t PKT_SPRINT_EXTRA    = 0x41;
    constexpr uint8_t PKT_BLOCK_SUMMARY   = 0x50;
    constexpr uint8_t PKT_BLOCK_STEPS     = 0x51;
    constexpr uint8_t PKT_GATE_SPLITS     = 0x60;
    constexpr uint8_t PKT_RESULT_COMMIT   = 0x7F;

    struct BleFrame
    {
        uint8_t data[MAX_PAYLOAD_BYTES]{};
        uint8_t len{0};
    };

    struct BleStatusSnapshot
    {
        vbt::SessionState session_state{vbt::SessionState::IdleModeSelect};
        vbt::ActivityMode activity_mode{vbt::ActivityMode::BarbellVbt};
        bool effort_in_progress{false};
        bool wifi_running{false};
        bool gates_running{false};
        bool result_valid{false};
        uint16_t set_number{0};
        uint8_t live_gates{0};
        uint8_t battery_pct{BATTERY_UNAVAILABLE};
        uint8_t live_count{0};
        uint16_t result_seq{0};
    };

    uint16_t u16Clamp(float val, float scale);
    int16_t s16Clamp(float val, float scale);
    uint32_t u32Clamp(float val, float scale);

    bool isActivityResultValid(const vbt::ActivityOutput& res);

    // Encodes the fixed 12-byte Status Characteristic (...0003) frame.
    BleFrame encodeStatusFrame(const BleStatusSnapshot& status);

    // Encodes a full Result Stream (...0004) burst for `res` into `outFrames` (all frames <= 20 bytes).
    // Returns the number of frames written (always ending with 0x7F Result Commit when capacity permits).
    size_t encodeResultFrames(
        const vbt::ActivityOutput& res,
        uint16_t resultSeq,
        BleFrame* outFrames,
        size_t maxFrames);
}
