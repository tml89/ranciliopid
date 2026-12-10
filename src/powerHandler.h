/**
 * @file powerHandler.h
 *
 * @brief Handler for digital power switch
 */
#pragma once

inline bool currStatePowerSwitchPressed = false;
inline bool lastPowerSwitchPressed = false;
inline unsigned long systemInitializedTime = 0;

// Timing for the momentary power switch gestures
inline unsigned long powerPressStartTime = 0;
inline bool powerFeedbackDone = false;
inline bool powerRebootDone = false;

// LED feedback overlay (evaluated in handleWS2812() in main.cpp)
// 0 = none, 1 = backflush toggle breathing, 2 = reboot warning
inline uint8_t ledFeedbackType = 0;
inline unsigned long ledFeedbackStart = 0;
inline unsigned long ledFeedbackEnd = 0; // 0 = no automatic end (hold window)

inline void triggerLedFeedback(uint8_t type) {
    ledFeedbackType = type;
    ledFeedbackStart = millis();
}

extern bool systemInitialized;

void performSafeShutdown();

inline void checkPowerSwitch() {
    if (!config.get<bool>("hardware.switches.power.enabled") || powerSwitch == nullptr) {
        return;
    }

    const bool powerSwitchPressed = powerSwitch->isPressed();
    const long currentMillis = millis();

    // Record when system was first initialized
    if (systemInitialized && systemInitializedTime == 0) {
        systemInitializedTime = currentMillis;
    }

    if (const int powerSwitchType = config.get<int>("hardware.switches.power.type"); powerSwitchType == Switch::TOGGLE) {
        if (powerSwitchPressed != lastPowerSwitchPressed) {
            lastPowerSwitchPressed = powerSwitchPressed;

            if (powerSwitchPressed) {
                if (machineState == kStandby || machineState == kPidDisabled) {
                    machineState = kPidNormal;
                    resetStandbyTimer(kPidNormal);
                    setRuntimePidState(true);

                    if (u8g2 != nullptr) {
                        u8g2->setPowerSave(0);
                    }
                }
            }
            else {
                if (machineState != kStandby) {
                    performSafeShutdown();
                    machineState = kStandby;
                    standbyModeRemainingTimeMillis = 0;
                    standbyModeRemainingTimeDisplayOffMillis = 0;
                }
            }
        }
    }
    else if (powerSwitchType == Switch::MOMENTARY) {
        const bool initializedLongEnough = systemInitialized && (currentMillis - systemInitializedTime > 5000);

        // Press edge
        if (powerSwitchPressed && !currStatePowerSwitchPressed) {
            currStatePowerSwitchPressed = true;
            powerPressStartTime = currentMillis;
            powerFeedbackDone = false;
            powerRebootDone = false;
        }
        // Release edge
        else if (!powerSwitchPressed && currStatePowerSwitchPressed) {
            currStatePowerSwitchPressed = false;
            const unsigned long pressDuration = (unsigned long)currentMillis - powerPressStartTime;

            // Releasing ends an active reboot warning (a reboot itself never returns here)
            if (ledFeedbackType == 2) {
                ledFeedbackType = 0;
            }

            if (pressDuration < 800) {
                // Short press: standby toggle (previous behaviour)
                if (machineState == kStandby) {
                    machineState = kPidNormal;
                    resetStandbyTimer(kPidNormal);
                    setRuntimePidState(true);

                    if (u8g2 != nullptr) {
                        u8g2->setPowerSave(0);
                    }
                }
                else {
                    performSafeShutdown();
                    machineState = kStandby;
                    standbyModeRemainingTimeMillis = 0;
                    standbyModeRemainingTimeDisplayOffMillis = 0;
                }
            }
            else if (pressDuration >= 1800 && pressDuration < 6000) {
                // Long press released: toggle backflush mode
                if (machineState == kPidNormal || machineState == kBackflush) {
                    backflushOn = !backflushOn;
                    if (ledFeedbackType != 3) {
                        ledFeedbackType = 3;
                        ledFeedbackStart = currentMillis;
                    }
                    ledFeedbackEnd = currentMillis + 2500; // fade out the breathing
                    LOGF(INFO, "Power long press: backflush mode %s", backflushOn ? "on" : "off");
                }
                else if (ledFeedbackType == 3) {
                    ledFeedbackType = 4;
                    ledFeedbackStart = currentMillis;
                }
            }
            else if (ledFeedbackType == 3) {
                ledFeedbackType = 4;
                ledFeedbackStart = currentMillis;
            }
        }

        // While held: show the toggle window, reboot warning at 12 s, reboot at 15 s
        if (powerSwitchPressed && initializedLongEnough) {
            const unsigned long pressDuration = (unsigned long)currentMillis - powerPressStartTime;

            // Window open: breathe in the target state colour so the user sees
            // that releasing now toggles the backflush mode
            if ((machineState == kPidNormal || machineState == kBackflush) && pressDuration >= 1800 && pressDuration < 6000) {
                if (ledFeedbackType != 3) {
                    ledFeedbackType = 3;
                    ledFeedbackStart = currentMillis;
                }
                ledFeedbackEnd = 0; // window open: no fade-out while held
            }
            else if (ledFeedbackType == 3 && ledFeedbackEnd == 0) {
                ledFeedbackType = 4; // window left without toggling: glide back
                ledFeedbackStart = currentMillis;
            }

            if (!powerFeedbackDone && pressDuration >= 12000) {
                triggerLedFeedback(2);
                powerFeedbackDone = true;
                LOG(INFO, "Power switch long press: reboot warning");
            }

            if (powerFeedbackDone && !powerRebootDone && pressDuration >= 15000) {
                powerRebootDone = true;
                LOG(INFO, "Power switch long press detected - initiating system reboot");

                if (u8g2 != nullptr) {
                    u8g2->setPowerSave(0);
                }

                // Display reboot message
                displayWrappedMessage("REBOOTING\nPlease wait...");
                delay(1000);

                performSafeShutdown();

                LOG(INFO, "System reboot initiated");

                if (u8g2 != nullptr) {
                    // if user has disabled display since last boot
                    if (!config.get<bool>("hardware.oled.enabled")) {
                        delay(2000);
                        u8g2->setPowerSave(1);
                    }
                }

                delay(500);

                ESP.restart();
            }
        }
    }
}

/**
 * @brief Check if power switch allows operation (for brew/steam/hot water handlers)
 * @return true if operation is allowed, false otherwise
 */
inline bool isPowerSwitchOperationAllowed() {
    if (!config.get<bool>("hardware.switches.power.enabled") || powerSwitch == nullptr) {
        return true; // No power switch configured, allow operation
    }

    if (const int powerSwitchType = config.get<int>("hardware.switches.power.type"); powerSwitchType == Switch::TOGGLE) {
        return powerSwitch->isPressed();
    }
    else if (powerSwitchType == Switch::MOMENTARY) {
        // For momentary switches, check machine state instead of switch state
        return machineState != kStandby;
    }

    return true;
}
