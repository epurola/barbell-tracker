#include "ui/UiManager.h"

#include "common/DebugLog.h"

namespace vbt::ui
{
    bool UiManager::begin()
    {
        pinMode(PIN_BTN_WIFI_TOGGLE, INPUT_PULLUP);
#ifdef LED_BUILTIN
        pinMode(LED_BUILTIN, OUTPUT);
#endif

        bleUi_.begin();
        webUi_.begin();
        updateStatusLed();

        VBT_LOGLN("[UI] Headless mode active (BLE + Wi-Fi Web UI; BOOT button toggles Wi-Fi)");
        return true;
    }

    void UiManager::updateStatusLed()
    {
#ifdef LED_BUILTIN
        // XIAO ESP32-S3 user LED is active LOW: ON when Wi-Fi Web UI is active.
        digitalWrite(LED_BUILTIN, webUi_.isRunning() ? LOW : HIGH);
#endif
    }

    void UiManager::pollWifiToggleButton()
    {
        const uint32_t now = millis();
        const bool pressed = (digitalRead(PIN_BTN_WIFI_TOGGLE) == LOW);

        if (pressed && !prevButtonPressed_ && (now - lastButtonEventMs_) > DEBOUNCE_MS)
        {
            lastButtonEventMs_ = now;
            if (webUi_.isRunning())
            {
                webUi_.end();
                VBT_LOGLN("[UI] Wi-Fi Web UI stopped (BLE-only)");
            }
            else
            {
                webUi_.begin();
                VBT_LOGLN("[UI] Wi-Fi Web UI started");
            }
            updateStatusLed();
        }

        prevButtonPressed_ = pressed;
    }

    void UiManager::update()
    {
        pollWifiToggleButton();
        webUi_.update();
        bleUi_.update(webUi_.isRunning());
    }
}
