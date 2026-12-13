#include "ui/UiManager.h"

#include <Seeed_GFX.h>
#include "board/boards/XIAO_LCD_Board.h"
#include "driver/tft/Driver_JD9853A.h"
#include "panel/Panel_TFT.h"
#include "touch/Touch_AXS5106L.h"
#include <cmath>
#include <cstdio>
#include "common/DebugLog.h"
#include "runtime/RuntimeTasks.h"

namespace
{
    Seeed_GFX display;
    // Shared reset is already handled by Board_XIAO_1inch47_Touch_Display; pass -1 for touch RST.
    Touch_AXS5106L touch(-1, vbt::ui::UiManager::PIN_TOUCH_IRQ, Wire, 172, 320);
    constexpr uint16_t COLOR_BG          = TFT_BLACK; // Pure black for max outdoor contrast
    constexpr uint16_t COLOR_CARD        = 0x10A3;    // Deep midnight slate
    constexpr uint16_t COLOR_ACCENT      = TFT_CYAN;
    constexpr uint16_t COLOR_START_BTN   = 0x0520;    // Vibrant green
    constexpr uint16_t COLOR_STOP_BG     = 0xA000;    // Crisp bold red
    constexpr uint16_t COLOR_TEXT        = TFT_WHITE;
    constexpr uint16_t COLOR_MUTED       = 0xDEFB;    // Bright crisp silver
    constexpr uint16_t COLOR_GOOD        = 0x2FE8;    // Bright lime-green
    constexpr uint16_t COLOR_WARN        = TFT_YELLOW;
    constexpr int16_t SCREEN_W           = 172;
    constexpr int16_t SCREEN_H           = 320;
    constexpr uint32_t DEBOUNCE_MS       = 180;
    constexpr int32_t SWIPE_THRESHOLD_PX = 35;

    const char* modeTitle(vbt::ActivityMode mode)
    {
        switch (mode)
        {
            case vbt::ActivityMode::BarbellVbt:    return "BARBELL";
            case vbt::ActivityMode::StandingJump:  return "JUMP";
            case vbt::ActivityMode::HurdleContact: return "HURDLES";
            case vbt::ActivityMode::SprintContact: return "SPRINT";
            case vbt::ActivityMode::BlockStart:    return "BLOCKS";
            default:                               return "UNKNOWN";
        }
    }

    const char* modeSubtitle(vbt::ActivityMode mode)
    {
        switch (mode)
        {
            case vbt::ActivityMode::BarbellVbt:    return "Barbell VBT";
            case vbt::ActivityMode::StandingJump:  return "CNS Readiness CMJ";
            case vbt::ActivityMode::HurdleContact: return "Plyo GCT & RSI";
            case vbt::ActivityMode::SprintContact: return "GCT, Freq & Asym";
            case vbt::ActivityMode::BlockStart:    return "First 16 Steps";
            default:                               return "";
        }
    }

    const char* modeMountHint(vbt::ActivityMode mode)
    {
        switch (mode)
        {
            case vbt::ActivityMode::BarbellVbt: return "Mount: Barbell";
            default:                            return "Mount: Lower Back";
        }
    }
}

namespace vbt::ui
{
    void UiManager::startWebUI()
    {
        webUi_.begin();
        forceRedraw_ = true;
    }

    void UiManager::stopWebUI()
    {
        webUi_.end();
        forceRedraw_ = true;
    }

    void UiManager::startBleUI()
    {
        bleUi_.begin();
        forceRedraw_ = true;
    }

    void UiManager::stopBleUI()
    {
        bleUi_.end();
        forceRedraw_ = true;
    }

    void UiManager::enterHeadlessMode()
    {
        // Mainly runs headless BLE-only; only ensure BLE is active if both radios are off.
        if (!bleUi_.isRunning() && !webUi_.isRunning())
        {
            bleUi_.begin();
        }
        headlessMode_ = true;
        display.fillScreen(TFT_BLACK);
        digitalWrite(PIN_LCD_BL, LOW);
    }

    void UiManager::exitHeadlessMode()
    {
        headlessMode_ = false;
        digitalWrite(PIN_LCD_BL, HIGH);
        forceRedraw_ = true;
    }

    bool UiManager::begin()
    {
        pinMode(PIN_BTN_USR1, INPUT_PULLUP);
        pinMode(PIN_BTN_USR2, INPUT_PULLUP);

        if (!display.begin<Board_XIAO_1inch47_Touch_Display<PIN_LCD_RST, PIN_LCD_BL>, Config_Seeed_1inch47_Touch_JD9853A>())
        {
            VBT_LOGLN("ERROR: JD9853A display initialization failed");
            return false;
        }
        
        if (!display.attachTouch(touch, display.panel().driver().bus()))
        {
            VBT_LOGLN("WARNING: AXS5106L touch attach failed (buttons still active)");
        }

        // Default to headless Bluetooth-only mode for Garmin watch control & max battery life.
        // Press USR2 at any time to wake the screen and toggle Wi-Fi or use onboard UI.
        bleUi_.begin();
        enterHeadlessMode();

        return true;
    }

    void UiManager::cycleMode(int delta)
    {
        selectedCard_ = (selectedCard_ + delta + CARD_COUNT) % CARD_COUNT;
        if (selectedCard_ < MODE_COUNT)
        {
            selectedMode_ = static_cast<ActivityMode>(selectedCard_);
        }
        forceRedraw_ = true;
    }

    void UiManager::handlePrimaryAction(SessionState state)
    {
        switch (state)
        {
            case SessionState::IdleModeSelect:
                if (!headlessMode_ && isSettingsCard())
                {
                    if (webUi_.isRunning()) stopWebUI();
                    else startWebUI();
                }
                else
                {
                    vbt::runtime::requestStartSession(selectedMode_, true);
                }
                break;
            case SessionState::Calibrating:
            case SessionState::Recording:    vbt::runtime::requestStopSession(); break;
            case SessionState::ResultsReady: vbt::runtime::requestNextSet(); break;
        }
    }

    void UiManager::handleSecondaryAction(SessionState state)
    {
        if (headlessMode_)
        {
            exitHeadlessMode();
            return;
        }

        switch (state)
        {
            case SessionState::IdleModeSelect: cycleMode(+1); break;
            case SessionState::Calibrating:
            case SessionState::Recording:
            case SessionState::ResultsReady:   vbt::runtime::requestModeSelect(); break;
        }
    }

    void UiManager::pollButtons()
    {
        const uint32_t nowMs = millis();
        const bool usr1Pressed = (digitalRead(PIN_BTN_USR1) == LOW);
        const bool usr2Pressed = (digitalRead(PIN_BTN_USR2) == LOW);

        if (nowMs - lastButtonEventMs_ >= DEBOUNCE_MS)
        {
            const SessionState state = vbt::runtime::activeSessionState();
            if (usr1Pressed && !prevUsr1Pressed_)
            {
                lastButtonEventMs_ = nowMs;
                handlePrimaryAction(state);
            }
            else if (usr2Pressed && !prevUsr2Pressed_)
            {
                lastButtonEventMs_ = nowMs;
                handleSecondaryAction(state);
            }
        }

        prevUsr1Pressed_ = usr1Pressed;
        prevUsr2Pressed_ = usr2Pressed;
    }

    void UiManager::pollTouch(SessionState state)
    {
        // Do not access I2C touch while Calibrating or Recording (Core 1 owns Wire at 500 Hz).
        if (state == SessionState::Calibrating || state == SessionState::Recording)
        {
            touchActive_ = false;
            return;
        }

        int32_t tx = 0;
        int32_t ty = 0;

        if (display.getTouch(&tx, &ty))
        {
            if (!touchActive_)
            {
                touchActive_ = true;
                touchStartX_ = tx;
                touchStartY_ = ty;
            }
            touchLastX_ = tx;
            touchLastY_ = ty;
            return;
        }

        if (!touchActive_) return;

        touchActive_ = false;
        const int32_t dx = touchLastX_ - touchStartX_;
        const int32_t dy = touchLastY_ - touchStartY_;

        if (state == SessionState::IdleModeSelect)
        {
            if (dx <= -SWIPE_THRESHOLD_PX)
            {
                cycleMode(+1);
                return;
            }
            if (dx >= SWIPE_THRESHOLD_PX)
            {
                cycleMode(-1);
                return;
            }
            if (std::abs(dx) < 20 && std::abs(dy) < 20)
            {
                if (isSettingsCard())
                {
                    if (touchLastY_ >= 256) enterHeadlessMode();
                    else if (touchLastY_ >= 202) handlePrimaryAction(state);
                    else if (touchLastY_ >= 152)
                    {
                        if (bleUi_.isRunning()) stopBleUI();
                        else startBleUI();
                    }
                }
                else if (touchLastY_ >= 210)
                {
                    handlePrimaryAction(state);
                }
            }
        }
        else if (state == SessionState::ResultsReady)
        {
            if (std::abs(dx) < 25 && std::abs(dy) < 25 && touchLastY_ >= 255)
            {
                if (touchLastX_ < SCREEN_W / 2) handlePrimaryAction(state);
                else handleSecondaryAction(state);
            }
        }
    }

    void UiManager::update()
    {
        // Consume remote Wi-Fi toggle commands sent from the Garmin watch on Core 0 uiTask.
        const int wifiReq = bleUi_.consumeWifiToggleRequest();
        if (wifiReq == 1)      stopWebUI();
        else if (wifiReq == 2) startWebUI();

        webUi_.update();
        bleUi_.update(webUi_.isRunning());
        pollButtons();
        const SessionState state = vbt::runtime::activeSessionState();

        // Keep selectedMode_ synced if a session was started remotely from BLE Watch or Phone Web UI.
        if (state != SessionState::IdleModeSelect)
        {
            selectedMode_ = vbt::runtime::activeActivityMode();
        }

        // In full Headless Mode, keep the screen & touch completely off (BLE Watch + optional Wi-Fi + USR1/USR2 active).
        if (headlessMode_)
        {
            return;
        }

        pollTouch(state);

        // Clear screen & turn off backlight 800 ms after entering Recording so the green GO! flash is clearly visible first.
        if (state == SessionState::Recording && !recordingBlOff_ && (millis() - recordingStartedMs_ >= 800))
        {
            display.fillScreen(TFT_BLACK);
            digitalWrite(PIN_LCD_BL, LOW);
            recordingBlOff_ = true;
        }

        const bool bleRunning  = bleUi_.isRunning();
        const bool bleLinked   = bleUi_.isClientConnected();
        const bool wifiRunning = webUi_.isRunning();
        const bool radioChanged = (state == SessionState::IdleModeSelect) &&
            (bleRunning != lastRenderedBleRunning_ ||
             bleLinked != lastRenderedBleLinked_ ||
             wifiRunning != lastRenderedWifiRunning_);

        if (!forceRedraw_ && !radioChanged && state == lastRenderedState_ && selectedCard_ == lastRenderedCard_) return;
        
        lastRenderedState_ = state;
        lastRenderedCard_ = selectedCard_;
        lastRenderedBleRunning_ = bleRunning;
        lastRenderedBleLinked_ = bleLinked;
        lastRenderedWifiRunning_ = wifiRunning;
        forceRedraw_ = false;
        switch (state)
        {
            case SessionState::IdleModeSelect:
                if (isSettingsCard()) renderSettingsCard();
                else renderModeSelectCard();
                digitalWrite(PIN_LCD_BL, HIGH);
                break;
            case SessionState::Calibrating:
                renderCalibratingScreen();
                digitalWrite(PIN_LCD_BL, HIGH);
                break;
            case SessionState::Recording:
                renderRecordingScreen();
                digitalWrite(PIN_LCD_BL, HIGH);
                recordingStartedMs_ = millis();
                recordingBlOff_ = false;
                break;
            case SessionState::ResultsReady:
                renderResultsScreen(vbt::runtime::latestActivityResult());
                digitalWrite(PIN_LCD_BL, HIGH);
                break;
        }
    }

    void UiManager::renderModeSelectCard()
    {
        display.fillScreen(COLOR_BG);

        for (int i = 0; i < CARD_COUNT; ++i)
        {
            const int16_t cx = 36 + i * 20;
            const uint16_t color = (i == selectedCard_) ? COLOR_ACCENT : COLOR_CARD;
            display.fillCircle(cx, 18, 4, color);
        }

        display.fillRoundRect(10, 34, SCREEN_W - 20, 174, 12, COLOR_CARD);
        display.drawRoundRect(10, 34, SCREEN_W - 20, 174, 12, COLOR_ACCENT);
        display.setTextColor(COLOR_ACCENT, COLOR_CARD);
        display.setTextSize(1);
        display.drawCentreString("< SWIPE / USR2 >", SCREEN_W / 2, 44, 2);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        display.drawCentreString(modeTitle(selectedMode_), SCREEN_W / 2, 74, 4);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString(modeSubtitle(selectedMode_), SCREEN_W / 2, 114, 2);
        display.drawCentreString(modeMountHint(selectedMode_), SCREEN_W / 2, 138, 2);

        if (bleUi_.isRunning())
        {
            const bool linked = bleUi_.isClientConnected();
            display.setTextColor(linked ? COLOR_GOOD : COLOR_ACCENT, COLOR_CARD);
            display.drawCentreString(linked ? "BLE: LINKED" : "BLE: ADV", SCREEN_W / 2, 162, 2);
        }
        if (webUi_.isRunning())
        {
            display.setTextColor(COLOR_GOOD, COLOR_CARD);
            display.drawCentreString("WIFI: vbt.local", SCREEN_W / 2, 182, 2);
        }

        display.fillRoundRect(14, 224, SCREEN_W - 28, 68, 10, COLOR_START_BTN);
        display.drawRoundRect(14, 224, SCREEN_W - 28, 68, 10, COLOR_GOOD);
        display.setTextColor(COLOR_TEXT, COLOR_START_BTN);
        display.drawCentreString("START", SCREEN_W / 2, 234, 4);
        display.drawCentreString("TAP OR USR1", SCREEN_W / 2, 266, 2);
    }

    void UiManager::renderSettingsCard()
    {
        display.fillScreen(COLOR_BG);

        for (int i = 0; i < CARD_COUNT; ++i)
        {
            const int16_t cx = 36 + i * 20;
            const uint16_t color = (i == selectedCard_) ? COLOR_ACCENT : COLOR_CARD;
            display.fillCircle(cx, 18, 4, color);
        }

        const bool wifiOn = webUi_.isRunning();
        const bool bleOn  = bleUi_.isRunning();
        const bool bleLinked = bleUi_.isClientConnected();

        display.fillRoundRect(10, 28, SCREEN_W - 20, 118, 12, COLOR_CARD);
        display.drawRoundRect(10, 28, SCREEN_W - 20, 118, 12, (bleLinked || wifiOn) ? COLOR_GOOD : COLOR_ACCENT);
        display.setTextColor(COLOR_ACCENT, COLOR_CARD);
        display.setTextSize(1);
        display.drawCentreString("< SWIPE / USR2 >", SCREEN_W / 2, 34, 2);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        display.drawCentreString("SETTINGS", SCREEN_W / 2, 52, 4);

        if (bleOn)
        {
            display.setTextColor(bleLinked ? COLOR_GOOD : COLOR_ACCENT, COLOR_CARD);
            display.drawCentreString(bleLinked ? "BLE: LINKED" : "BLE: ADV", SCREEN_W / 2, 82, 2);
        }
        else
        {
            display.setTextColor(COLOR_MUTED, COLOR_CARD);
            display.drawCentreString("BLE: OFF", SCREEN_W / 2, 82, 2);
        }

        if (wifiOn)
        {
            display.setTextColor(COLOR_GOOD, COLOR_CARD);
            display.drawCentreString("VBT-Tracker 12345678", SCREEN_W / 2, 104, 1);
            display.setTextColor(COLOR_ACCENT, COLOR_CARD);
            display.drawCentreString("http://vbt.local", SCREEN_W / 2, 120, 2);
        }
        else
        {
            display.setTextColor(COLOR_MUTED, COLOR_CARD);
            display.drawCentreString("WIFI: OFF (BT only)", SCREEN_W / 2, 112, 2);
        }

        // Button 1: Toggle BLE Watch Mode
        const uint16_t bleBtnBg = bleOn ? COLOR_START_BTN : COLOR_CARD;
        const uint16_t bleBtnBorder = bleOn ? COLOR_GOOD : COLOR_ACCENT;
        display.fillRoundRect(14, 152, SCREEN_W - 28, 46, 10, bleBtnBg);
        display.drawRoundRect(14, 152, SCREEN_W - 28, 46, 10, bleBtnBorder);
        display.setTextColor(COLOR_TEXT, bleBtnBg);
        display.drawCentreString(bleOn ? "BLE: ON" : "BLE: OFF", SCREEN_W / 2, 157, 4);
        display.drawCentreString("GARMIN WATCH", SCREEN_W / 2, 181, 1);

        // Button 2: Toggle Phone Wi-Fi Web UI (also USR1 on Settings card)
        const uint16_t wifiBtnBg = wifiOn ? COLOR_STOP_BG : COLOR_START_BTN;
        const uint16_t wifiBtnBorder = wifiOn ? COLOR_WARN : COLOR_GOOD;
        display.fillRoundRect(14, 206, SCREEN_W - 28, 46, 10, wifiBtnBg);
        display.drawRoundRect(14, 206, SCREEN_W - 28, 46, 10, wifiBtnBorder);
        display.setTextColor(COLOR_TEXT, wifiBtnBg);
        display.drawCentreString(wifiOn ? "WIFI OFF" : "WIFI ON", SCREEN_W / 2, 211, 4);
        display.drawCentreString("TAP OR USR1", SCREEN_W / 2, 235, 1);

        // Button 3: Headless Mode (Screen OFF; keeps BLE/Wi-Fi as configured)
        display.fillRoundRect(14, 260, SCREEN_W - 28, 50, 10, COLOR_CARD);
        display.drawRoundRect(14, 260, SCREEN_W - 28, 50, 10, COLOR_ACCENT);
        display.setTextColor(COLOR_ACCENT, COLOR_CARD);
        display.drawCentreString("HEADLESS", SCREEN_W / 2, 265, 4);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString("SCREEN OFF (USR2 WAKE)", SCREEN_W / 2, 293, 1);
    }

    void UiManager::renderCalibratingScreen()
    {
        display.fillScreen(COLOR_BG);
        display.drawRoundRect(10, 40, SCREEN_W - 20, 240, 12, COLOR_WARN);
        display.setTextColor(COLOR_WARN, COLOR_BG);
        display.setTextSize(1);
        display.drawCentreString("HOLD STILL", SCREEN_W / 2, 102, 4);
        display.setTextColor(COLOR_TEXT, COLOR_BG);
        display.drawCentreString("Calibrating (1s)", SCREEN_W / 2, 152, 2);
        display.drawCentreString("Do not move", SCREEN_W / 2, 180, 2);
    }

    void UiManager::renderRecordingScreen()
    {
        display.fillScreen(COLOR_START_BTN);
        display.setTextColor(COLOR_TEXT, COLOR_START_BTN);
        display.setTextSize(1);
        display.drawCentreString("GO!", SCREEN_W / 2, 46, 4);
        display.drawCentreString("RECORDING", SCREEN_W / 2, 86, 4);
        display.drawCentreString(modeTitle(selectedMode_), SCREEN_W / 2, 128, 2);
        display.fillRoundRect(14, 166, SCREEN_W - 28, 92, 10, COLOR_BG);
        display.drawRoundRect(14, 166, SCREEN_W - 28, 92, 10, COLOR_GOOD);
        display.setTextColor(COLOR_GOOD, COLOR_BG);
        display.drawCentreString("500 Hz ACTIVE", SCREEN_W / 2, 184, 2);
        display.setTextColor(COLOR_TEXT, COLOR_BG);
        display.drawCentreString("Press USR1 to stop", SCREEN_W / 2, 218, 2);
    }

    void UiManager::renderResultsScreen(const ActivityOutput& result)
    {
        display.fillScreen(COLOR_BG);

        if (result.mode == ActivityMode::BarbellVbt)
        {
            renderBarbellResults(result);
        }
        else if (result.mode == ActivityMode::StandingJump)
        {
            renderJumpResults(result);
        }
        else if (result.mode == ActivityMode::HurdleContact)
        {
            renderHurdleResults(result);
        }
        else if (result.mode == ActivityMode::SprintContact)
        {
            renderSprintResults(result);
        }
        else if (result.mode == ActivityMode::BlockStart)
        {
            renderBlockStartResults(result);
        }
        else
        {
            display.setTextColor(COLOR_ACCENT, COLOR_BG);
            display.setTextSize(2);
            display.drawCentreString(modeTitle(result.mode), SCREEN_W / 2, 30, 1);
            display.setTextColor(COLOR_TEXT, COLOR_BG);
            display.setTextSize(1);
            display.drawCentreString("Mode skeleton ready", SCREEN_W / 2, 130, 1);
        }

        display.fillRoundRect(6, 262, 78, 52, 8, COLOR_START_BTN);
        display.setTextColor(COLOR_TEXT, COLOR_START_BTN);
        display.setTextSize(1);
        display.drawCentreString("NEXT SET", 45, 270, 2);
        display.drawCentreString("(USR1)", 45, 294, 1);
        display.fillRoundRect(88, 262, 78, 52, 8, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString("MODES", 127, 270, 2);
        display.drawCentreString("(USR2)", 127, 294, 1);
    }

    void UiManager::renderBarbellResults(const ActivityOutput& result)
    {
        char buf[36];
        const bool over10 = (result.rep.rep_number > 0 && result.rep.velocity_loss_percent >= 10.0f);
        display.setTextSize(1);
        if (over10)
        {
            display.fillRect(0, 0, SCREEN_W, 24, COLOR_STOP_BG);
            display.setTextColor(COLOR_TEXT, COLOR_STOP_BG);
            snprintf(buf, sizeof(buf), "LOSS -%.0f%% (>10%%!)", result.rep.velocity_loss_percent);
            display.drawCentreString(buf, SCREEN_W / 2, 4, 2);
        }
        else
        {
            display.setTextColor(COLOR_ACCENT, COLOR_BG);
            snprintf(buf, sizeof(buf), "SET %lu (%luR) -%.0f%%",
                static_cast<unsigned long>(result.set_number),
                static_cast<unsigned long>(result.rep.rep_number),
                result.rep.velocity_loss_percent);
            display.drawCentreString(buf, SCREEN_W / 2, 6, 2);
        }

        if (result.rep.rep_number == 0)
        {
            display.setTextColor(COLOR_WARN, COLOR_BG);
            display.setTextSize(2);
            display.drawCentreString("0 REPS", SCREEN_W / 2, 100, 1);
            display.setTextSize(1);
            display.drawCentreString("Min depth: 10 cm", SCREEN_W / 2, 140, 2);
            return;
        }

        display.fillRoundRect(8, 26, SCREEN_W - 16, 86, 8, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.setTextSize(1);
        display.drawCentreString("BEST VEL (m/s)", SCREEN_W / 2, 30, 2);
        display.setTextColor(COLOR_GOOD, COLOR_CARD);
        display.setTextSize(3);
        snprintf(buf, sizeof(buf), "%.2f", result.rep.best_mean_velocity_mps);
        display.drawCentreString(buf, SCREEN_W / 2, 52, 1);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        display.setTextSize(1);
        snprintf(buf, sizeof(buf), "AVG:%.2f ROM:%.0fcm",
            result.rep.set_mean_velocity_mps,
            result.rep.range_of_motion_m * 100.0f);
        display.drawCentreString(buf, SCREEN_W / 2, 90, 2);

        const uint32_t count = result.rep.rep_number < RepMetrics::MAX_SET_REPS ? result.rep.rep_number : RepMetrics::MAX_SET_REPS;
        const float bestVel = result.rep.best_mean_velocity_mps;

        for (uint32_t i = 0; i < count; ++i)
        {
            const int16_t col = (i % 2 == 0) ? 10 : 92;
            const int16_t row = 120 + static_cast<int16_t>(i / 2) * 27;
            const float v = result.rep.rep_mean_velocity_mps[i];
            const float dropPct = (bestVel > 0.001f) ? (100.0f * (bestVel - v) / bestVel) : 0.0f;
            if (dropPct >= 10.0f)
            {
                display.setTextColor(TFT_RED, COLOR_BG);
            }
            else if (dropPct <= 0.5f)
            {
                display.setTextColor(COLOR_GOOD, COLOR_BG);
            }
            else
            {
                display.setTextColor(COLOR_TEXT, COLOR_BG);
            }
            snprintf(buf, sizeof(buf), "R%lu: %.2f", static_cast<unsigned long>(i + 1), v);
            display.drawString(buf, col, row, 2);
        }
        display.setTextColor(COLOR_TEXT, COLOR_BG);
    }

    void UiManager::renderJumpResults(const ActivityOutput& result)
    {
        char buf[36];
        display.setTextColor(COLOR_ACCENT, COLOR_BG);
        display.setTextSize(1);
        snprintf(buf, sizeof(buf), "JUMP %lu (%lu JUMPS)",
            static_cast<unsigned long>(result.set_number),
            static_cast<unsigned long>(result.jump.jump_number));
        display.drawCentreString(buf, SCREEN_W / 2, 6, 2);

        if (result.jump.jump_number == 0)
        {
            display.setTextColor(COLOR_WARN, COLOR_BG);
            display.setTextSize(2);
            display.drawCentreString("0 JUMPS", SCREEN_W / 2, 100, 1);
            display.setTextSize(1);
            display.drawCentreString("Stand still first", SCREEN_W / 2, 140, 2);
            return;
        }

        display.fillRoundRect(8, 26, SCREEN_W - 16, 86, 8, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.setTextSize(1);
        display.drawCentreString("BEST JUMP (cm)", SCREEN_W / 2, 30, 2);
        display.setTextColor(COLOR_GOOD, COLOR_CARD);
        display.setTextSize(3);
        snprintf(buf, sizeof(buf), "%.1f", result.jump.best_jump_height_cm);
        display.drawCentreString(buf, SCREEN_W / 2, 52, 1);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        display.setTextSize(1);
        snprintf(buf, sizeof(buf), "AVG:%.1f FLT:%.0fms",
            result.jump.mean_jump_height_cm, result.jump.flight_time_ms);
        display.drawCentreString(buf, SCREEN_W / 2, 90, 2);
        display.setTextColor(COLOR_TEXT, COLOR_BG);
        const uint32_t count = result.jump.jump_number < JumpMetrics::MAX_SET_JUMPS ? result.jump.jump_number : JumpMetrics::MAX_SET_JUMPS;

        for (uint32_t i = 0; i < count; ++i)
        {
            const int16_t col = (i % 2 == 0) ? 10 : 92;
            const int16_t row = 124 + static_cast<int16_t>(i / 2) * 32;
            snprintf(buf, sizeof(buf), "J%lu: %.1f", static_cast<unsigned long>(i + 1), result.jump.jump_heights_cm[i]);
            display.drawString(buf, col, row, 2);
        }
    }

    void UiManager::renderHurdleResults(const ActivityOutput& result)
    {
        char buf[36];
        display.setTextColor(COLOR_ACCENT, COLOR_BG);
        display.setTextSize(1);
        snprintf(buf, sizeof(buf), "HURDLES %lu (%lu HOPS)",
            static_cast<unsigned long>(result.set_number),
            static_cast<unsigned long>(result.hurdle.contact_number));
        display.drawCentreString(buf, SCREEN_W / 2, 6, 2);

        if (!result.hurdle.valid || result.hurdle.contact_number == 0)
        {
            display.setTextColor(COLOR_WARN, COLOR_BG);
            display.setTextSize(2);
            display.drawCentreString("0 HOPS", SCREEN_W / 2, 100, 1);
            display.setTextSize(1);
            display.drawCentreString("Hop & rebound", SCREEN_W / 2, 140, 2);
            return;
        }

        // Hero card: Best RSI + Mean RSI & Min GCT
        display.fillRoundRect(8, 26, SCREEN_W - 16, 86, 8, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.setTextSize(1);
        display.drawCentreString("BEST RSI (m/s)", SCREEN_W / 2, 30, 2);
        display.setTextColor(COLOR_GOOD, COLOR_CARD);
        display.setTextSize(3);
        snprintf(buf, sizeof(buf), "%.2f", result.hurdle.best_rsi);
        display.drawCentreString(buf, SCREEN_W / 2, 52, 1);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        display.setTextSize(1);
        snprintf(buf, sizeof(buf), "AVG:%.2f MIN:%.0fms",
            result.hurdle.mean_rsi, result.hurdle.min_contact_time_ms);
        display.drawCentreString(buf, SCREEN_W / 2, 90, 2);

        // 2x2 mini-cards: Mean GCT, Min GCT, Last Height, Last Flight
        display.fillRoundRect(8, 120, 75, 62, 6, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString("AVG GCT", 45, 124, 2);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        snprintf(buf, sizeof(buf), "%.0f", result.hurdle.mean_contact_time_ms);
        display.drawCentreString(buf, 45, 148, 4);

        display.fillRoundRect(89, 120, 75, 62, 6, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString("MIN GCT", 126, 124, 2);
        display.setTextColor(COLOR_GOOD, COLOR_CARD);
        snprintf(buf, sizeof(buf), "%.0f", result.hurdle.min_contact_time_ms);
        display.drawCentreString(buf, 126, 148, 4);

        display.fillRoundRect(8, 190, 75, 62, 6, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString("HEIGHT", 45, 194, 2);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        snprintf(buf, sizeof(buf), "%.1f", result.hurdle.jump_height_cm);
        display.drawCentreString(buf, 45, 218, 4);

        display.fillRoundRect(89, 190, 75, 62, 6, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString("FLIGHT", 126, 194, 2);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        snprintf(buf, sizeof(buf), "%.0f", result.hurdle.flight_time_ms);
        display.drawCentreString(buf, 126, 218, 4);
    }

    void UiManager::renderSprintResults(const ActivityOutput& result)
    {
        char buf[36];
        display.setTextColor(COLOR_ACCENT, COLOR_BG);
        display.setTextSize(1);
        snprintf(buf, sizeof(buf), "SPRINT %lu (%lu STEPS)",
            static_cast<unsigned long>(result.set_number),
            static_cast<unsigned long>(result.sprint.step_count));
        display.drawCentreString(buf, SCREEN_W / 2, 6, 2);

        if (!result.sprint.valid || result.sprint.step_count == 0)
        {
            if (result.gates.count >= 2)
            {
                display.fillRoundRect(8, 56, SCREEN_W - 16, 94, 8, COLOR_CARD);
                display.setTextColor(COLOR_MUTED, COLOR_CARD);
                display.setTextSize(1);
                display.drawCentreString("GATE SPLIT (s)", SCREEN_W / 2, 64, 2);
                display.setTextColor(COLOR_GOOD, COLOR_CARD);
                display.setTextSize(3);
                snprintf(buf, sizeof(buf), "%.3f", result.gates.total_seconds);
                display.drawCentreString(buf, SCREEN_W / 2, 94, 1);
                return;
            }
            display.setTextColor(COLOR_WARN, COLOR_BG);
            display.setTextSize(2);
            display.drawCentreString("0 STEPS", SCREEN_W / 2, 100, 1);
            display.setTextSize(1);
            display.drawCentreString("Min 4 steps", SCREEN_W / 2, 140, 2);
            return;
        }

        // Hero card: Mean GCT + Min GCT & Mean Flight
        display.fillRoundRect(8, 26, SCREEN_W - 16, 86, 8, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.setTextSize(1);
        display.drawCentreString("MEAN GCT (ms)", SCREEN_W / 2, 30, 2);
        display.setTextColor(COLOR_GOOD, COLOR_CARD);
        display.setTextSize(3);
        snprintf(buf, sizeof(buf), "%.0f", result.sprint.mean_contact_time_ms);
        display.drawCentreString(buf, SCREEN_W / 2, 52, 1);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        display.setTextSize(1);
        snprintf(buf, sizeof(buf), "MIN:%.0f  FLT:%.0f",
            result.sprint.min_contact_time_ms, result.sprint.mean_flight_time_ms);
        display.drawCentreString(buf, SCREEN_W / 2, 90, 2);

        // 2x2 mini-cards: Step Freq, Asymmetry, Drift, Gate / Last Step
        display.fillRoundRect(8, 120, 75, 62, 6, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString("FREQ Hz", 45, 124, 2);
        display.setTextColor(COLOR_TEXT, COLOR_CARD);
        snprintf(buf, sizeof(buf), "%.2f", result.sprint.step_frequency_hz);
        display.drawCentreString(buf, 45, 148, 4);

        display.fillRoundRect(89, 120, 75, 62, 6, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString("ASYM %", 126, 124, 2);
        display.setTextColor(result.sprint.odd_even_asymmetry_percent > 5.0f ? COLOR_WARN : COLOR_TEXT, COLOR_CARD);
        snprintf(buf, sizeof(buf), "%.1f", result.sprint.odd_even_asymmetry_percent);
        display.drawCentreString(buf, 126, 148, 4);

        display.fillRoundRect(8, 190, 75, 62, 6, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.drawCentreString("DRIFT", 45, 194, 2);
        display.setTextColor(result.sprint.contact_drift_ms > 5.0f ? COLOR_WARN : COLOR_TEXT, COLOR_CARD);
        snprintf(buf, sizeof(buf), "%+.0f", result.sprint.contact_drift_ms);
        display.drawCentreString(buf, 45, 218, 4);

        display.fillRoundRect(89, 190, 75, 62, 6, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        if (result.gates.count >= 2)
        {
            display.drawCentreString("GATE s", 126, 194, 2);
            display.setTextColor(COLOR_GOOD, COLOR_CARD);
            snprintf(buf, sizeof(buf), "%.2f", result.gates.total_seconds);
            display.drawCentreString(buf, 126, 218, 4);
        }
        else
        {
            display.drawCentreString("LAST ms", 126, 194, 2);
            display.setTextColor(COLOR_TEXT, COLOR_CARD);
            snprintf(buf, sizeof(buf), "%.0f", result.sprint.last_contact_time_ms);
            display.drawCentreString(buf, 126, 218, 4);
        }
    }

    void UiManager::renderBlockStartResults(const ActivityOutput& result)
    {
        char buf[36];
        display.setTextColor(COLOR_ACCENT, COLOR_BG);
        display.setTextSize(1);
        snprintf(buf, sizeof(buf), "BLOCK %lu (%lu STEPS)",
            static_cast<unsigned long>(result.set_number),
            static_cast<unsigned long>(result.block_start.step_count));
        display.drawCentreString(buf, SCREEN_W / 2, 6, 2);

        if (!result.block_start.valid)
        {
            display.setTextColor(COLOR_WARN, COLOR_BG);
            display.setTextSize(2);
            display.drawCentreString("NO START", SCREEN_W / 2, 100, 1);
            display.setTextSize(1);
            display.drawCentreString("Hold SET 0.3s", SCREEN_W / 2, 140, 2);
            return;
        }

        // Hero card: 0 -> Finish gate time if gates triggered, else Peak Drive Accel
        display.fillRoundRect(8, 26, SCREEN_W - 16, 86, 8, COLOR_CARD);
        display.setTextColor(COLOR_MUTED, COLOR_CARD);
        display.setTextSize(1);
        if (result.gates.count >= 2)
        {
            display.drawCentreString("0 -> FINISH (s)", SCREEN_W / 2, 30, 2);
            display.setTextColor(COLOR_GOOD, COLOR_CARD);
            display.setTextSize(3);
            snprintf(buf, sizeof(buf), "%.3f", result.gates.total_seconds);
            display.drawCentreString(buf, SCREEN_W / 2, 52, 1);
            display.setTextColor(COLOR_TEXT, COLOR_CARD);
            display.setTextSize(1);
            snprintf(buf, sizeof(buf), "SR:%.1fHz DRV:%.1f",
                result.block_start.stride_rate_hz, result.block_start.peak_drive_accel_mps2);
            display.drawCentreString(buf, SCREEN_W / 2, 90, 2);
        }
        else
        {
            display.drawCentreString("PEAK DRIVE", SCREEN_W / 2, 30, 2);
            display.setTextColor(COLOR_GOOD, COLOR_CARD);
            display.setTextSize(3);
            snprintf(buf, sizeof(buf), "%.1f", result.block_start.peak_drive_accel_mps2);
            display.drawCentreString(buf, SCREEN_W / 2, 52, 1);
            display.setTextColor(COLOR_TEXT, COLOR_CARD);
            display.setTextSize(1);
            snprintf(buf, sizeof(buf), "SR:%.1fHz SET:%.0fd",
                result.block_start.stride_rate_hz, result.block_start.set_pitch_deg);
            display.drawCentreString(buf, SCREEN_W / 2, 90, 2);
        }

        // First 16 steps breakdown (2 columns x 8 rows: S1..S16)
        const uint32_t steps = result.block_start.step_count < BlockStartMetrics::MAX_BLOCK_STEPS
            ? result.block_start.step_count
            : BlockStartMetrics::MAX_BLOCK_STEPS;
        display.setTextSize(1);
        for (uint32_t i = 0; i < steps; ++i)
        {
            const int16_t col = (i % 2 == 0) ? 4 : 88;
            const int16_t row = 118 + static_cast<int16_t>(i / 2) * 24;
            display.setTextColor(COLOR_ACCENT, COLOR_BG);
            snprintf(buf, sizeof(buf), "S%lu:", static_cast<unsigned long>(i + 1));
            display.drawString(buf, col, row, 2);
            display.setTextColor(COLOR_TEXT, COLOR_BG);
            snprintf(buf, sizeof(buf), "%.0f %.0fd",
                result.block_start.step_contact_time_ms[i],
                result.block_start.step_pitch_deg[i]);
            display.drawString(buf, col + 28, row, 2);
        }
    }
}

