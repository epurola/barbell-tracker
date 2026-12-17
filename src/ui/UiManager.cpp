#include "ui/UiManager.h"

#include "common/DebugLog.h"

namespace vbt::ui
{
    bool UiManager::begin()
    {
        pinMode(PIN_BTN_WIFI_TOGGLE, INPUT_PULLUP);

        bleUi_.begin();
        webUi_.begin();

        VBT_LOGLN("[UI] Headless mode active (BLE + Wi-Fi Web UI; BOOT button toggles Wi-Fi)");
        return true;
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
