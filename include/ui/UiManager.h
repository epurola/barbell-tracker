#pragma once

#include <Arduino.h>
#include <cstdint>

#include "ui/BleWatchUi.h"
#include "ui/HeadlessWebUi.h"

namespace vbt::ui
{
    class UiManager
    {
    public:
        // XIAO ESP32-S3 onboard BOOT button (GPIO 0, active LOW) toggles Wi-Fi Web UI.
        static constexpr int PIN_BTN_WIFI_TOGGLE = 0;

        bool begin();

        // Call periodically (~40 Hz) on Core 0.
        void update();

    private:
        void pollWifiToggleButton();
        void updateStatusLed();

        static constexpr uint32_t DEBOUNCE_MS = 250;

        HeadlessWebUi webUi_{};
        BleWatchUi bleUi_{};
        bool prevButtonPressed_{false};
        uint32_t lastButtonEventMs_{0};
    };
}
