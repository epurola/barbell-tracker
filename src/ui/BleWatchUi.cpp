#include "ui/BleWatchUi.h"

#include <Arduino.h>
#include <NimBLEDevice.h>

#include "common/DebugLog.h"
#include "runtime/GateReceiver.h"
#include "runtime/RuntimeTasks.h"

namespace
{
    struct BleRuntimeHooks
    {
        std::atomic<bool>* clientConnected{nullptr};
        std::atomic<bool>* statusSubscribed{nullptr};
        std::atomic<bool>* resultSubscribed{nullptr};
        std::atomic<bool>* syncRequested{nullptr};
        std::atomic<bool>* restartAdvPending{nullptr};
        std::atomic<bool>* clearTxQueuePending{nullptr};
        std::atomic<uint8_t>* pendingWifiCmd{nullptr};
    };

    BleRuntimeHooks gHooks{};
    NimBLEServer* gServer = nullptr;
    NimBLECharacteristic* gCmdChar = nullptr;
    NimBLECharacteristic* gStatusChar = nullptr;
    NimBLECharacteristic* gResultChar = nullptr;

    class VbtServerCallbacks final : public NimBLEServerCallbacks
    {
    public:
        void onConnect(NimBLEServer* /*pServer*/, NimBLEConnInfo& /*connInfo*/) override
        {
            if (gHooks.clientConnected) gHooks.clientConnected->store(true, std::memory_order_release);
            VBT_LOGLN("[BLE] Watch connected");
        }

        void onDisconnect(NimBLEServer* /*pServer*/, NimBLEConnInfo& /*connInfo*/, int /*reason*/) override
        {
            if (gHooks.clientConnected)     gHooks.clientConnected->store(false, std::memory_order_release);
            if (gHooks.statusSubscribed)    gHooks.statusSubscribed->store(false, std::memory_order_release);
            if (gHooks.resultSubscribed)    gHooks.resultSubscribed->store(false, std::memory_order_release);
            if (gHooks.clearTxQueuePending) gHooks.clearTxQueuePending->store(true, std::memory_order_release);
            if (gHooks.restartAdvPending)   gHooks.restartAdvPending->store(true, std::memory_order_release);
            VBT_LOGLN("[BLE] Watch disconnected — will restart advertising");
        }
    };

    class VbtCmdCallbacks final : public NimBLECharacteristicCallbacks
    {
    public:
        // Runs on NimBLE host task: ONLY call lock-free RuntimeTasks request* or set atomics!
        void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& /*connInfo*/) override
        {
            if (pCharacteristic == nullptr) return;
            const NimBLEAttValue val = pCharacteristic->getValue();
            if (val.size() < vbt::ble::CMD_PAYLOAD_BYTES) return;

            const uint8_t cmdId = val.data()[0];
            const uint8_t arg   = val.data()[1];

            switch (cmdId)
            {
                case vbt::ble::CMD_START_SESSION:
                    if (arg <= static_cast<uint8_t>(vbt::ActivityMode::BlockStart))
                    {
                        vbt::runtime::requestStartSession(static_cast<vbt::ActivityMode>(arg), true);
                    }
                    break;

                case vbt::ble::CMD_STOP_SESSION:
                    vbt::runtime::requestStopSession();
                    break;

                case vbt::ble::CMD_NEXT_SET:
                    vbt::runtime::requestNextSet();
                    break;

                case vbt::ble::CMD_MODE_SELECT:
                    vbt::runtime::requestModeSelect();
                    break;

                case vbt::ble::CMD_SYNC_STATUS:
                    if (gHooks.syncRequested)
                    {
                        gHooks.syncRequested->store(true, std::memory_order_release);
                    }
                    break;

                case vbt::ble::CMD_TOGGLE_WIFI:
                    if (gHooks.pendingWifiCmd)
                    {
                        if (arg == 0)      gHooks.pendingWifiCmd->store(1, std::memory_order_release);
                        else if (arg == 1) gHooks.pendingWifiCmd->store(2, std::memory_order_release);
                    }
                    break;

                default:
                    break;
            }
        }
    };

    class VbtStatusSubCallbacks final : public NimBLECharacteristicCallbacks
    {
    public:
        void onSubscribe(NimBLECharacteristic* /*pCharacteristic*/, NimBLEConnInfo& /*connInfo*/, uint16_t subValue) override
        {
            const bool enabled = (subValue & 0x0001u) != 0;
            if (gHooks.statusSubscribed) gHooks.statusSubscribed->store(enabled, std::memory_order_release);
        }
    };

    class VbtResultSubCallbacks final : public NimBLECharacteristicCallbacks
    {
    public:
        void onSubscribe(NimBLECharacteristic* /*pCharacteristic*/, NimBLEConnInfo& /*connInfo*/, uint16_t subValue) override
        {
            const bool enabled = (subValue & 0x0001u) != 0;
            if (gHooks.resultSubscribed) gHooks.resultSubscribed->store(enabled, std::memory_order_release);
        }
    };

    VbtServerCallbacks gServerCallbacks{};
    VbtCmdCallbacks gCmdCallbacks{};
    VbtStatusSubCallbacks gStatusSubCallbacks{};
    VbtResultSubCallbacks gResultSubCallbacks{};
}

namespace vbt::ui
{
    void BleWatchUi::begin()
    {
        if (running_) return;

        gHooks.clientConnected     = &clientConnected_;
        gHooks.statusSubscribed    = &statusSubscribed_;
        gHooks.resultSubscribed    = &resultSubscribed_;
        gHooks.syncRequested       = &syncRequested_;
        gHooks.restartAdvPending   = &restartAdvPending_;
        gHooks.clearTxQueuePending = &clearTxQueuePending_;
        gHooks.pendingWifiCmd      = &pendingWifiCmd_;

        clientConnected_.store(false, std::memory_order_release);
        statusSubscribed_.store(false, std::memory_order_release);
        resultSubscribed_.store(false, std::memory_order_release);
        syncRequested_.store(false, std::memory_order_release);
        restartAdvPending_.store(false, std::memory_order_release);
        clearTxQueuePending_.store(false, std::memory_order_release);
        pendingWifiCmd_.store(0, std::memory_order_release);

        hasLastStatus_ = false;
        txHead_ = 0;
        txCount_ = 0;

        NimBLEDevice::init(vbt::ble::DEVICE_NAME);
        NimBLEDevice::setPower(6);

        gServer = NimBLEDevice::createServer();
        gServer->setCallbacks(&gServerCallbacks);
        gServer->advertiseOnDisconnect(true);

        NimBLEService* service = gServer->createService(vbt::ble::SERVICE_UUID);

        gCmdChar = service->createCharacteristic(
            vbt::ble::CMD_CHAR_UUID,
            NIMBLE_PROPERTY::WRITE);
        gCmdChar->setCallbacks(&gCmdCallbacks);

        gStatusChar = service->createCharacteristic(
            vbt::ble::STATUS_CHAR_UUID,
            NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
        gStatusChar->setCallbacks(&gStatusSubCallbacks);

        gResultChar = service->createCharacteristic(
            vbt::ble::RESULT_CHAR_UUID,
            NIMBLE_PROPERTY::NOTIFY);
        gResultChar->setCallbacks(&gResultSubCallbacks);

        // Seed initial 12-byte Status payload so an immediate GATT READ returns valid version=1 data.
        vbt::ble::BleStatusSnapshot initSnap{};
        initSnap.session_state = vbt::runtime::activeSessionState();
        initSnap.activity_mode = vbt::runtime::activeActivityMode();
        initSnap.battery_pct   = vbt::ble::BATTERY_UNAVAILABLE;
        initSnap.result_seq    = resultSeq_;
        const vbt::ble::BleFrame initFrame = vbt::ble::encodeStatusFrame(initSnap);
        gStatusChar->setValue(initFrame.data, initFrame.len);

        gServer->start();

        // Primary advertisement carries Flags + 128-bit Service UUID (21 bytes <= 31-byte BLE limit).
        // Scan response carries the Complete Local Name ("VBT-Tracker").
        NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
        NimBLEAdvertisementData advData;
        advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
        advData.addServiceUUID(vbt::ble::SERVICE_UUID);

        NimBLEAdvertisementData scanData;
        scanData.setName(vbt::ble::DEVICE_NAME, true);

        adv->setAdvertisementData(advData);
        adv->setScanResponseData(scanData);
        adv->enableScanResponse(true);
        adv->start();

        running_ = true;
        VBT_LOGLN("[BLE] GATT server started — advertising VBT-Tracker");
    }

    void BleWatchUi::end()
    {
        if (!running_) return;

        running_ = false;
        txHead_ = 0;
        txCount_ = 0;

        if (gServer != nullptr)
        {
            gServer->advertiseOnDisconnect(false);
        }

        NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
        if (adv != nullptr && adv->isAdvertising())
        {
            adv->stop();
        }

        if (gServer != nullptr && gServer->getConnectedCount() > 0)
        {
            const auto peers = gServer->getPeerDevices();
            for (const uint16_t handle : peers)
            {
                gServer->disconnect(handle);
            }
        }

        gCmdChar = nullptr;
        gStatusChar = nullptr;
        gResultChar = nullptr;
        gServer = nullptr;

        NimBLEDevice::deinit(true);

        clientConnected_.store(false, std::memory_order_release);
        statusSubscribed_.store(false, std::memory_order_release);
        resultSubscribed_.store(false, std::memory_order_release);
        syncRequested_.store(false, std::memory_order_release);
        restartAdvPending_.store(false, std::memory_order_release);
        clearTxQueuePending_.store(false, std::memory_order_release);
        pendingWifiCmd_.store(0, std::memory_order_release);
        hasLastStatus_ = false;

        VBT_LOGLN("[BLE] GATT server stopped — radio powered down");
    }

    int BleWatchUi::consumeWifiToggleRequest()
    {
        return static_cast<int>(pendingWifiCmd_.exchange(0, std::memory_order_acq_rel));
    }

    void BleWatchUi::enqueueResultBurst(const vbt::ActivityOutput& res)
    {
        txHead_ = 0;
        txCount_ = vbt::ble::encodeResultFrames(res, resultSeq_, txQueue_, vbt::ble::MAX_RESULT_FRAMES);
    }

    void BleWatchUi::publishStatus(const vbt::ble::BleStatusSnapshot& snap, bool notifyClient)
    {
        if (gStatusChar == nullptr) return;
        const vbt::ble::BleFrame frame = vbt::ble::encodeStatusFrame(snap);
        gStatusChar->setValue(frame.data, frame.len);
        if (notifyClient && clientConnected_.load(std::memory_order_acquire) &&
            statusSubscribed_.load(std::memory_order_acquire))
        {
            gStatusChar->notify();
        }
    }

    void BleWatchUi::update(bool wifiRunning)
    {
        if (!running_) return;

        if (clearTxQueuePending_.exchange(false, std::memory_order_acq_rel))
        {
            txHead_ = 0;
            txCount_ = 0;
        }

        if (restartAdvPending_.exchange(false, std::memory_order_acq_rel))
        {
            NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
            if (adv != nullptr && !adv->isAdvertising())
            {
                adv->start();
            }
        }

        const uint32_t nowMs = millis();
        const vbt::SessionState state = vbt::runtime::activeSessionState();
        const vbt::ActivityMode mode  = vbt::runtime::activeActivityMode();
        const bool effort             = vbt::runtime::isEffortInProgress();
        const bool gatesRunning       = vbt::runtime::gateReceiver().isRunning();
        const uint8_t liveGates       = gatesRunning ? vbt::runtime::gateReceiver().liveCount() : 0;
        const uint8_t liveCount       = (state == vbt::SessionState::Recording) ? vbt::runtime::activeLiveCount() : 0;
        uint16_t setNum               = static_cast<uint16_t>(vbt::runtime::activeSetNumber() & 0xFFFFu);

        const bool enteredResults = (state == vbt::SessionState::ResultsReady &&
                                     (!hasLastStatus_ || lastState_ != vbt::SessionState::ResultsReady));
        const bool syncNow        = syncRequested_.exchange(false, std::memory_order_acq_rel);

        if (enteredResults)
        {
            ++resultSeq_;
            const vbt::ActivityOutput res = vbt::runtime::latestActivityResult();
            lastResultValid_ = vbt::ble::isActivityResultValid(res);
            setNum = static_cast<uint16_t>(res.set_number & 0xFFFFu);
            enqueueResultBurst(res);
        }
        else if (state != vbt::SessionState::ResultsReady)
        {
            lastResultValid_ = false;
            txHead_ = 0;
            txCount_ = 0;
        }
        else if (syncNow)
        {
            const vbt::ActivityOutput res = vbt::runtime::latestActivityResult();
            lastResultValid_ = vbt::ble::isActivityResultValid(res);
            setNum = static_cast<uint16_t>(res.set_number & 0xFFFFu);
            enqueueResultBurst(res);
        }

        const bool stateChanged        = !hasLastStatus_ || (state != lastState_);
        const bool modeChanged         = !hasLastStatus_ || (mode != lastMode_);
        const bool wifiChanged         = !hasLastStatus_ || (wifiRunning != lastWifiRunning_);
        const bool effortChanged       = !hasLastStatus_ || (effort != lastEffort_);
        const bool gatesRunningChanged = !hasLastStatus_ || (gatesRunning != lastGatesRunning_);
        const bool recordingPeriodic   = (state == vbt::SessionState::Recording) &&
                                         (nowMs - lastRecordingNotifyMs_ >= 1000u) &&
                                         (liveGates != lastLiveGates_ || liveCount != lastLiveCount_);

        if (stateChanged || modeChanged || wifiChanged || effortChanged || gatesRunningChanged || recordingPeriodic || syncNow)
        {
            vbt::ble::BleStatusSnapshot snap{};
            snap.session_state      = state;
            snap.activity_mode      = mode;
            snap.effort_in_progress = effort;
            snap.wifi_running       = wifiRunning;
            snap.gates_running      = gatesRunning;
            snap.result_valid       = lastResultValid_;
            snap.set_number         = setNum;
            snap.live_gates         = liveGates;
            snap.battery_pct        = vbt::ble::BATTERY_UNAVAILABLE;
            snap.live_count         = liveCount;
            snap.result_seq         = resultSeq_;

            publishStatus(snap, true);

            hasLastStatus_   = true;
            lastState_       = state;
            lastMode_        = mode;
            lastWifiRunning_ = wifiRunning;
            lastEffort_      = effort;
            lastGatesRunning_= gatesRunning;
            lastLiveGates_   = liveGates;
            lastLiveCount_   = liveCount;
            if (state == vbt::SessionState::Recording)
            {
                lastRecordingNotifyMs_ = nowMs;
            }
        }

        // Emit 1 Result Stream frame per uiTask tick (~25 ms spacing, non-blocking).
        if (txHead_ < txCount_ &&
            gResultChar != nullptr &&
            clientConnected_.load(std::memory_order_acquire) &&
            resultSubscribed_.load(std::memory_order_acquire))
        {
            const vbt::ble::BleFrame& frame = txQueue_[txHead_++];
            gResultChar->setValue(frame.data, frame.len);
            gResultChar->notify();
        }
    }
}
