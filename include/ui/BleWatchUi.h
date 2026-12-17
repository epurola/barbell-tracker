#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "ble/BleProtocol.h"
#include "contracts/ModeTypes.h"

namespace vbt::ui
{
    // Core 0 NimBLE GATT server for companion Garmin Forerunner 265 app (GarminVBT).
    // Mirrors HeadlessWebUi lifecycle: begin(), end(), update(), isRunning().
    class BleWatchUi
    {
    public:
        void begin();
        void end();

        // Call periodically (~40 Hz) from UiManager::update() on Core 0.
        void update(bool wifiRunning);

        bool isRunning() const { return running_; }
        bool isClientConnected() const { return clientConnected_.load(std::memory_order_acquire); }

        // Returns 0 = none, 1 = turn Wi-Fi OFF, 2 = turn Wi-Fi ON.
        int consumeWifiToggleRequest();

    private:
        void enqueueResultBurst(const vbt::ActivityOutput& res);
        void publishStatus(const vbt::ble::BleStatusSnapshot& snap, bool notifyClient);

        bool running_{false};
        std::atomic<bool> clientConnected_{false};
        std::atomic<bool> statusSubscribed_{false};
        std::atomic<bool> resultSubscribed_{false};
        std::atomic<bool> syncRequested_{false};
        std::atomic<bool> restartAdvPending_{false};
        std::atomic<bool> clearTxQueuePending_{false};
        std::atomic<uint8_t> pendingWifiCmd_{0}; // 0=none, 1=off, 2=on

        bool hasLastStatus_{false};
        vbt::SessionState lastState_{vbt::SessionState::IdleModeSelect};
        vbt::ActivityMode lastMode_{vbt::ActivityMode::BarbellVbt};
        bool lastWifiRunning_{false};
        bool lastEffort_{false};
        bool lastGatesRunning_{false};
        bool lastResultValid_{false};
        uint8_t lastLiveGates_{0};
        uint8_t lastLiveCount_{0};
        uint32_t lastRecordingNotifyMs_{0};
        uint16_t resultSeq_{0};

        vbt::ble::BleFrame txQueue_[vbt::ble::MAX_RESULT_FRAMES]{};
        size_t txHead_{0};
        size_t txCount_{0};
    };
}
