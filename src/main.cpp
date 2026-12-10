/**
 * @file main.cpp
 *
 * @brief Main sketch
 *
 * @version 4.0.0 Master
 */

// STL includes
#include <map>

// Libraries & Dependencies
#include "Logger.h"
#include <ArduinoOTA.h>
#include <LittleFS.h>
#include <PID_v1.h>  // for PID calculation
#include <U8g2lib.h> // i2c display
#include <WiFiManager.h>
#include <os.h>

// Includes
#include "Config.h"
#include "ParameterRegistry.h"

// Utilities
#include "utils/Timer.h"

// Hardware classes
#include "hardware/GPIOPin.h"
#include "hardware/IOSwitch.h"
#include "hardware/LED.h"
#include "hardware/Relay.h"
#include "hardware/StandardLED.h"
#include <FastLED.h>
#include <Preferences.h>
#include "hardware/Switch.h"
#include "hardware/pinmapping.h"
#include "hardware/tempsensors/TempSensorDallas.h"
#include "hardware/tempsensors/TempSensorTSIC.h"

// User configuration & defaults
#include "defaults.h"

hw_timer_t* timer = nullptr;

#include "hardware/pressureSensor.h"
#include <Wire.h>

Config config;

enum MachineState {
    kInit = 0,
    kPidNormal = 10,
    kBrew = 20,
    kManualFlush = 25,
    kSteam = 30,
    kHotWater = 40,
    kBackflush = 50,
    kPidDisabled = 60,
    kWaterTankEmpty = 70,
    kStandby = 80,
    kEmergencyStop = 100,
    kSensorError = 110,
};

struct EnumOption {
        MachineState state;
        const char* name;
};

constexpr EnumOption machineStateOptions[] = {{kInit, "Init"},
                                              {kPidNormal, "PID Normal"},
                                              {kBrew, "Brew"},
                                              {kManualFlush, "Manual Flush"},
                                              {kHotWater, "Hot Water"},
                                              {kSteam, "Steam"},
                                              {kBackflush, "Backflush"},
                                              {kWaterTankEmpty, "Water Tank Empty"},
                                              {kEmergencyStop, "Emergency Stop"},
                                              {kPidDisabled, "PID Disabled"},
                                              {kStandby, "Standby Mode"},
                                              {kSensorError, "Sensor Error"}};

MachineState machineState = kInit;
MachineState lastmachinestate = kInit;
int lastmachinestatepid = -1;

bool offlineMode = false;
uint8_t displayOffline = 0;

inline bool systemInitialized = false;

// Display
U8G2* u8g2 = nullptr;

bool featureFullscreenBrewTimer = false;
bool featureFullscreenManualFlushTimer = false;
bool featureFullscreenHotWaterTimer = false;
double postBrewTimerDuration = POST_BREW_TIMER_DURATION;
bool featureHeatingLogo = false;

// WiFi
WiFiManager wm;
constexpr unsigned long wifiConnectionDelay = WIFICONNECTIONDELAY;
constexpr unsigned int maxWifiReconnects = MAXWIFIRECONNECTS;
String hostname = "silvia";
auto pass = WM_PASS;
unsigned long lastWifiConnectionAttempt = millis();
uint8_t wifiReconnects = 0; // actual number of reconnects
bool restartAfterAP = false;

// OTA
String otaPass;

// Pressure sensor
float inputPressure = 0;
float inputPressureFilter = 0;
const unsigned long intervalPressure = 100;
unsigned long previousMillisPressure; // initialisation at the end of init()

// timing flags
bool timingDebugActive = false;
bool includeDisplayInLogs = false;
bool displayBufferReady = false;
bool displayUpdateRunning = false;
bool websiteUpdateRunning = false;
bool mqttUpdateRunning = false;
bool hassioUpdateRunning = false;
bool temperatureUpdateRunning = false;
unsigned long lastDisplayUpdate = 0;

#include "utils/timingDebug.h"

Switch* waterTankSensor = nullptr;

GPIOPin* statusLedPin = nullptr;
GPIOPin* brewLedPin = nullptr;
GPIOPin* steamLedPin = nullptr;

LED* statusLed = nullptr;
LED* brewLed = nullptr;
LED* steamLed = nullptr;

// NeoPixel LEDs
#define NUM_LEDS 2
#define POWER_LED 0
#define STATUS_LED 1
#define NUM_LEDS_CUP 6
#define BRIGHTNESS 32
CRGB leds[NUM_LEDS];
CRGB CupLeds[NUM_LEDS_CUP];

// Shot counters (NVS-persistent)
Preferences shotPrefs;
unsigned int shotsTotal = 0;
unsigned int shotsSinceBF = 0;
unsigned int backflushCount = 0;
int bfThreshold = 30;
int startYear = 0;
int startMonth = 0;
int startDay = 0;
unsigned long backflushStartTime = 0;

GPIOPin* heaterRelayPin = nullptr;
GPIOPin* pumpRelayPin = nullptr;
GPIOPin* valveRelayPin = nullptr;

Relay* heaterRelay = nullptr;
Relay* pumpRelay = nullptr;
Relay* valveRelay = nullptr;

Switch* powerSwitch = nullptr;
Switch* brewSwitch = nullptr;
Switch* steamSwitch = nullptr;
Switch* hotWaterSwitch = nullptr;

TempSensor* tempSensor = nullptr;

#include "isr.h"

// Method forward declarations
void setSteamMode(bool steamMode);
void setPIDTunings(bool usePonM);
void setBDPIDTunings();
void setRuntimePidState(bool enabled);
void loopcalibrate();
void loopPid();
void setCupLight(CRGB color);
void handleStandardLED();
void handleWS2812();
void loopLED();
void updateShotCounters();
void checkWaterTank();
void printMachineState();
char const* machinestateEnumToString(MachineState machineState);
inline std::vector<const char*> getMachineStateOptions();
float filterPressureValue(float input);
int writeSysParamsToMQTT(bool continueOnError);
void updateStandbyTimer();
void resetStandbyTimer();
void wiFiReset();

// debugging water pump actions
String hotWaterStateDebug = "off";
String lastHotWaterStateDebug = "off";

// system parameters
bool pidON = false;
bool usePonM = false;
double brewSetpoint = SETPOINT;
double brewTempOffset = TEMPOFFSET;
double setpoint = brewSetpoint;
double steamSetpoint = STEAMSETPOINT;
double steamKp = STEAMKP;
double aggKp = AGGKP;
double aggTn = AGGTN;
double aggTv = AGGTV;
double aggIMax = AGGIMAX;
double emaFactor = EMA_FACTOR;

// PID - values for offline brew detection
bool useBDPID = false;
double aggbKp = AGGBKP;
double aggbTn = AGGBTN;
double aggbTv = AGGBTV;
double aggbKi = (aggbTn == 0) ? 0 : aggbKp / aggbTn;
double aggbKd = aggbTv * aggbKp;
double aggKi = (aggTn == 0) ? 0 : aggKp / aggTn;
double aggKd = aggTv * aggKp;

double brewPidDelay = BREW_PID_DELAY; // Time PID will be disabled after brew started

bool standbyModeOn = false;
double standbyModeTime = STANDBY_MODE_TIME;

#include "standby.h"

// Variables to hold PID values (Temp input, Heater output)
double temperature, pidOutput;
bool steamON = false;
bool steamFirstON = false;

PID bPID(&temperature, &pidOutput, &setpoint, aggKp, aggKi, aggKd, 1, DIRECT);

#include "brewHandler.h"
#include "hotWaterHandler.h"

// Other variables
boolean emergencyStop = false;                // Emergency stop if temperature is too high
constexpr double EmergencyStopTemp = 145;     // Temp EmergencyStopTemp
float inX = 0, inY = 0, inOld = 0, inSum = 0; // used for filterPressureValue()
boolean setupDone = false;

// Water tank sensor
boolean waterTankFull = true;
Timer loopWaterTank(&checkWaterTank, 200); // Check water tank level every 200 ms

// PID controller
unsigned long previousMillistemp; // initialisation at the end of init()
unsigned long previousMillisTimer;

double setpointTemp;
double previousInput = 0;

// Embedded HTTP Server
#include "embeddedWebserver.h"

struct cmp_str {
        bool operator()(char const* a, char const* b) const {
            return strcmp(a, b) < 0;
        }
};

// MQTT
bool hassioFailed = false;
bool mqtt_was_connected = false;

#include "mqtt.h"

std::map<const char*, const char*, cmp_str> mqttVars;
std::map<const char*, std::function<double()>, cmp_str> mqttSensors = {};

unsigned long lastTempEvent = 0;
unsigned long tempEventInterval = 1000;

Timer hassioDiscoveryTimer(&sendHASSIODiscoveryMsg, 300000);

/**
 * @brief Get Wifi signal strength and set signalBars for display
 */
int getSignalStrength() {
    if (offlineMode) return 0;

    long rssi;

    if (WiFi.status() == WL_CONNECTED) {
        rssi = WiFi.RSSI();
    }
    else {
        rssi = -100;
    }

    if (rssi >= -50) {
        return 4;
    }
    else if (rssi < -50 && rssi >= -65) {
        return 3;
    }
    else if (rssi < -65 && rssi >= -75) {
        return 2;
    }
    else if (rssi < -75 && rssi >= -80) {
        return 1;
    }

    return 0;
}

bool shouldDisplayBrewTimer();
void u8g2_prepare();

#include "display/displayTemplateManager.h"

Timer printDisplayTimer(&DisplayTemplateManager::printScreen, 100);

#include "powerHandler.h"
#include "scaleHandler.h"
#include "steamHandler.h"

// Emergency stop if temp is too high
void testEmergencyStop() {
    if (temperature > EmergencyStopTemp && emergencyStop == false) {
        emergencyStop = true;
    }
    else if (temperature < (brewSetpoint + 5) && emergencyStop == true) {
        emergencyStop = false;
    }
}

/**
 * @brief Switch to offline mode if maxWifiReconnects were exceeded during boot
 */
void initOfflineMode() {
    LOG(INFO, "Start offline mode with saved values, no wifi :(");
    offlineMode = true;
    mqtt_enabled = false;
    mqtt_hassio_enabled = false;
    WiFi.softAP(hostname.c_str(), pass);

    if ("hardware.oled.enabled") {
        if (!config.get<bool>("system.offline_mode")) {
            displayOffline = 1; // don't block, this may have happened at any time
        }
        else {
            displayLogo(String(langstring_offlineAP) + "\n" + hostname);
            delay(2000); // blocking ok as this happens during boot
            displayLogo(hostname + "\n" + WiFi.softAPIP().toString());
            delay(2000);
        }
    }
}

/**
 * @brief Check if Wifi is connected, if not reconnect abort function if offline, or brew is running
 */
void checkWifi() {
    static uint8_t wifiConnectCounter = 1;
    static bool wifiConnectedHandled = false;
    if (offlineMode || checkBrewActive()) return;

    // Try to connect and if it does not succeed, enter offline mode
    if ((millis() - lastWifiConnectionAttempt >= wifiConnectionDelay) && (wifiReconnects <= maxWifiReconnects)) {
        if (WiFi.status() != WL_CONNECTED) { // check WiFi connection status
            wifiConnectedHandled = false;

            if (wifiConnectCounter == 1) {
                wifiReconnects++;
                LOGF(INFO, "Attempting WIFI (re-)connection: %i", wifiReconnects);
                wm.disconnect();
                WiFi.begin();
            }

            delay(20);                // give WIFI some time to connect

            if (WiFi.status() != WL_CONNECTED && wifiConnectCounter < 100) {
                wifiConnectCounter++; // reconnect counter, maximum waiting time for reconnect = 20*100ms plus loop times
            }
            else {
                if (wifiConnectCounter == 100) {
                    LOGF(INFO, "Wifi Reconnection failed - %i loops", wifiConnectCounter);
                    lastWifiConnectionAttempt = millis();
                    wifiConnectCounter = 1;
                }
            }
        }
        else {
            if (wifiConnectedHandled == false) {
                LOGF(INFO, "Wifi Reconnected - %i loops", wifiConnectCounter);
                wifiConnectedHandled = true;
                wifiConnectCounter = 1;
            }
        }
    }

    if (wifiReconnects >= maxWifiReconnects && WiFi.status() != WL_CONNECTED) {
        // no wifi connection after trying connection, initiate offline mode
        initOfflineMode();
    }
    else {
        if (WiFi.status() == WL_CONNECTED) {
            wifiReconnects = 0;
        }
    }
}

/**
 * @brief Filter input value using exponential moving average filter (using fixed coefficients)
 *      After ~28 cycles the input is set to 99,66% if the real input value sum of inX and inY
 *      multiplier must be 1 increase inX multiplier to make the filter faster
 */
float filterPressureValue(const float input) {
    inX = static_cast<float>(input * 0.3);
    inY = static_cast<float>(inOld * 0.7);
    inSum = inX + inY;
    inOld = inSum;

    return inSum;
}

/**
 * @brief Handle the different states of the machine
 */
void handleMachineState() {
    switch (machineState) {
        case kInit:
            if (!pidON) {
                machineState = kPidDisabled;
            }
            else {
                machineState = kPidNormal;
            }

            if (!waterTankFull) {
                machineState = kWaterTankEmpty;
            }

            if (tempSensor != nullptr && tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kPidNormal:
            if (brew()) {
                machineState = kBrew;

                if (standbyModeOn) {
                    resetStandbyTimer(machineState);
                }
            }

            if (manualFlush()) {
                machineState = kManualFlush;

                if (standbyModeOn) {
                    resetStandbyTimer(machineState);
                }
            }

            if (steamON) {
                machineState = kSteam;

                if (standbyModeOn) {
                    resetStandbyTimer(machineState);
                }
            }

            if (checkHotWaterStates()) {
                machineState = kHotWater;

                if (standbyModeOn) {
                    resetStandbyTimer(machineState);
                }
            }

            if (backflushOn) {
                machineState = kBackflush;

                if (standbyModeOn) {
                    resetStandbyTimer(machineState);
                }
            }

            if (!pidON && machineState != kStandby) {
                machineState = kPidDisabled;
            }

            if (!waterTankFull) {
                machineState = kWaterTankEmpty;
            }

            if (standbyModeOn && standbyModeRemainingTimeMillis == 0) {
                machineState = kStandby;
                setRuntimePidState(false);
            }

            if (emergencyStop) {
                machineState = kEmergencyStop;
            }

            if (tempSensor != nullptr && tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kBrew:
            if (!brew()) {
                machineState = kPidNormal;
            }

            if (machineState != kBrew) {
                MQTTReCnctCount = 0; // allow MQTT to try to reconnect if exiting brew mode
            }

            if (!pidON) {
                machineState = kPidDisabled;
            }

            if (emergencyStop) {
                machineState = kEmergencyStop;
            }

            if (tempSensor != nullptr && tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kManualFlush:
            if (!manualFlush()) {
                machineState = kPidNormal;
            }

            if (!pidON) {
                machineState = kPidDisabled;
            }

            if (emergencyStop) {
                machineState = kEmergencyStop;
            }

            if (tempSensor != nullptr && tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kHotWater:
            if (!checkHotWaterStates()) {
                machineState = kPidNormal;
            }

            if (!pidON) {
                machineState = kPidDisabled;
            }

            if (emergencyStop) {
                machineState = kEmergencyStop;
            }

            if (tempSensor != nullptr && tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kSteam:
            if (!steamON) {
                machineState = kPidNormal;
            }

            if (checkHotWaterStates()) {
                machineState = kHotWater;

                if (standbyModeOn) {
                    resetStandbyTimer(machineState);
                }
            }

            if (pidON == 0) {
                machineState = kPidDisabled;
            }

            if (standbyModeOn && standbyModeRemainingTimeMillis == 0) {
                machineState = kStandby;
                setRuntimePidState(false);
                setSteamMode(false);
            }

            if (emergencyStop) {
                machineState = kEmergencyStop;
            }

            if (tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kBackflush:
            backflush();

            if (!backflushOn) {
                machineState = kPidNormal;
            }

            if (currBackflushState == kBackflushIdle) {
                if (manualFlush()) {
                    machineState = kManualFlush;
                }
            }
            else {
                if (standbyModeOn) {
                    resetStandbyTimer(machineState);
                }
            }

            if (!pidON) {
                machineState = kPidDisabled;
            }

            if (!waterTankFull && (currBackflushState == kBackflushIdle || currBackflushState == kBackflushFinished)) {
                machineState = kWaterTankEmpty;
            }

            if (standbyModeOn && standbyModeRemainingTimeMillis == 0) {
                machineState = kStandby;
                setRuntimePidState(false);
            }

            if (emergencyStop) {
                machineState = kEmergencyStop;
            }

            if (tempSensor != nullptr && tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kEmergencyStop:
            if (!emergencyStop) {
                machineState = kPidNormal;
            }

            if (!pidON) {
                machineState = kPidDisabled;
            }

            if (tempSensor != nullptr && tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kWaterTankEmpty:
            if (waterTankFull) {
                machineState = kPidNormal;

                if (standbyModeOn) {
                    resetStandbyTimer(machineState);
                }
            }

            if (!pidON) {
                machineState = kPidDisabled;
            }

            if (tempSensor != nullptr && tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kPidDisabled:
            if (pidON) {
                machineState = kPidNormal;
            }

            if (standbyModeOn && standbyModeRemainingTimeMillis == 0) {
                machineState = kStandby;
                setRuntimePidState(false);
            }

            if (tempSensor != nullptr && tempSensor->hasError()) {
                machineState = kSensorError;
            }

            break;

        case kStandby:
            {
                if (standbyModeRemainingTimeDisplayOffMillis == 0 && u8g2 != nullptr) {
                    u8g2->setPowerSave(1);
                }

                if (pidON) {
                    machineState = kPidNormal;
                    resetStandbyTimer(machineState);

                    if (u8g2 != nullptr) {
                        u8g2->setPowerSave(0);
                    }
                }

                if (brew()) {
                    setRuntimePidState(true);
                    machineState = kBrew;
                    resetStandbyTimer(machineState);

                    if (u8g2 != nullptr) {
                        u8g2->setPowerSave(0);
                    }
                }

                if (manualFlush()) {
                    setRuntimePidState(true);
                    machineState = kManualFlush;
                    resetStandbyTimer(machineState);

                    if (u8g2 != nullptr) {
                        u8g2->setPowerSave(0);
                    }
                }

                if (checkHotWaterStates()) {
                    setRuntimePidState(true);
                    machineState = kHotWater;
                    resetStandbyTimer(machineState);

                    if (u8g2 != nullptr) {
                        u8g2->setPowerSave(0);
                    }
                }

                if (steamON) {
                    setRuntimePidState(true);
                    machineState = kSteam;
                    resetStandbyTimer(machineState);

                    if (u8g2 != nullptr) {
                        u8g2->setPowerSave(0);
                    }
                }

                if (backflushOn) {
                    machineState = kBackflush;
                    resetStandbyTimer(machineState);

                    if (u8g2 != nullptr) {
                        u8g2->setPowerSave(0);
                    }
                }

                if (tempSensor != nullptr && tempSensor->hasError()) {
                    if (u8g2 != nullptr) {
                        u8g2->setPowerSave(0);
                    }

                    machineState = kSensorError;
                }

                if (machineState != kStandby) {
                    MQTTReCnctCount = 0; // allow MQTT to try to reconnect if exiting standby
                }

                break;
            }

        case kSensorError:
            machineState = kSensorError;
            break;
    }

    if (machineState != lastmachinestate) {
        printMachineState();
        lastmachinestate = machineState;
    }
}

void printMachineState() {
    LOGF(DEBUG, "new machineState: %s -> %s", machinestateEnumToString(lastmachinestate), machinestateEnumToString(machineState));
}

inline const char* machinestateEnumToString(MachineState state) {
    for (auto& opt : machineStateOptions) {
        if (opt.state == state) {
            return opt.name;
        }
    }

    return "Unknown";
}

inline std::vector<const char*> getMachineStateOptions() {
    std::vector<const char*> options;

    for (auto& opt : machineStateOptions) {
        options.push_back(opt.name);
    }

    return options;
}

/**
 * @brief Set up internal WiFi hardware
 */
void wiFiSetup() {
    wm.setCleanConnect(true);
    wm.setConnectTimeout(10); // using 10s to connect to WLAN, 5s is sometimes too short!
    wm.setBreakAfterConfig(true);
    wm.setConnectRetries(3);

    if (wm.getWiFiIsSaved()) {
        LOG(INFO, "Connecting to WiFi");
    }

    wm.setHostname(hostname.c_str());
    wm.setEnableConfigPortal(false); // doesnt start config portal within autoconnect
    wm.setDisableConfigPortal(true); // disables config portal on wifi save
    bool wifiConnected = wm.autoConnect(hostname.c_str(), pass);

    if (!wifiConnected) {
        wm.setConfigPortalTimeout(1);  // prompt config portal to update password
        wifiConnected = wm.startConfigPortal(hostname.c_str(), pass);
        wm.setConfigPortalTimeout(60); // sec timeout for captive portal

        if (u8g2 != nullptr) {
            displayLogo(String(langstring_portalAP) + "\n" + hostname);
        }

        wifiConnected = wm.startConfigPortal(hostname.c_str(), pass);

        if (wifiConnected) {
            restartAfterAP = true;
        }
    }

    if (wifiConnected) {
        if (!config.save()) {
            LOG(ERROR, "Failed to save config to filesystem!");
        }

        char ipStr[16];
        IPAddress ip = WiFi.localIP();
        snprintf(ipStr, sizeof(ipStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
        LOGF(INFO, "WiFi connected - IP = %s", ipStr);

        byte mac[6];
        WiFi.macAddress(mac);
        char fullMac[18];
        snprintf(fullMac, sizeof(fullMac), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        LOGF(INFO, "MAC-ADDRESS: %s", fullMac);

        if (u8g2 != nullptr) {
            displayLogo(String(langstring_connectwifi) + '\n' + wm.getWiFiSSID(true));
            delay(1500);

            if (config.get<int>("display.template") == 4) {
                snprintf(ipStr, sizeof(ipStr), "%u\n%u\n%u\n%u", ip[0], ip[1], ip[2], ip[3]);
            }

            displayLogo(String(langstring_connectip) + '\n' + String(ipStr));
        }

        if (restartAfterAP) {
            LOG(INFO, "Restarting after successful Wifi configuration");
            delay(1000);
            ESP.restart();
        }
    }
    else {
        LOG(INFO, "WiFi connection timed out...");

        if (u8g2 != nullptr) {
            displayLogo(String(langstring_nowifi[0]) + '\n' + String(langstring_nowifi[1]));
        }

        wm.disconnect();
        delay(1000);

        initOfflineMode();
    }
}

void wiFiReset() {
    wm.resetSettings();

    if (!config.save()) {
        LOG(ERROR, "Failed to save config to filesystem!");
    }

    delay(500);
    ESP.restart();
}

void testTimer(void) {
    static unsigned int lastIsrWatchdog = 0;

    if (millis() - previousMillisTimer > 2000) {
        if ((isrWatchdog == lastIsrWatchdog) && (isTimer1Enabled())) {
            LOG(ERROR, "Timer1 stopped, restarting timer");
            heaterRelay->off();
            disableTimer1();
            delay(10);
            enableTimer1();
        }

        previousMillisTimer = millis();
        lastIsrWatchdog = isrWatchdog;
    }
}

extern const char sysVersion[] = STR(AUTO_VERSION);

void setup() {
    // Start serial console
    Serial.begin(115200);

    // Initialize the logger
    Logger::init(23);

    if (!config.begin()) {
        LOG(ERROR, "Failed to load config from filesystem!");
    }

    if (config.get<bool>("hardware.leds.steam.enabled")) {
        LOG(WARNING, "Steam LED interferes with USB console communication");
    }

    hostname = config.get<String>("system.hostname");

    ParameterRegistry::getInstance().initialize(config);

    if (!ParameterRegistry::getInstance().isReady()) {
        LOG(ERROR, "Failed to initialize ParameterRegistry!");
        // TODO Error handling
    }
    else {
        ParameterRegistry::getInstance().syncGlobalVariables();
    }

    // Initialize shot counters from NVS (high-frequency counters only)
    // Threshold + start-date are loaded from config.json via syncGlobalVariables() above
    if (!shotPrefs.begin("shotcounters", false)) {
        LOG(WARNING, "Failed to open NVS shotcounters - counters will be lost on reboot");
    } else {
        shotsTotal = shotPrefs.getUInt("total", 0);
        shotsSinceBF = shotPrefs.getUInt("sinceBF", 0);
        backflushCount = shotPrefs.getUInt("bfCount", 0);

        // One-time migration: move threshold + start-date from shotPrefs to config.json
        uint8_t oldThreshold = shotPrefs.getUChar("bfThresh", 255);
        if (oldThreshold != 255) {
            LOGF(INFO, "Migrating bfThreshold=%u from shotPrefs to config.json", oldThreshold);
            config.set<int>("bf_reminder_threshold", (int)oldThreshold);
            bfThreshold = oldThreshold;
            shotPrefs.remove("bfThresh");
        }
        uint16_t oldYear = shotPrefs.getUShort("startY", 0);
        if (oldYear > 0) {
            LOGF(INFO, "Migrating startYear=%u from shotPrefs to config.json", oldYear);
            config.set<int>("start_date_year", (int)oldYear);
            startYear = oldYear;
            shotPrefs.remove("startY");
        }
        uint8_t oldMonth = shotPrefs.getUChar("startM", 255);
        if (oldMonth != 255) {
            config.set<int>("start_date_month", (int)oldMonth);
            startMonth = oldMonth;
            shotPrefs.remove("startM");
        }
        uint8_t oldDay = shotPrefs.getUChar("startD", 255);
        if (oldDay != 255) {
            config.set<int>("start_date_day", (int)oldDay);
            startDay = oldDay;
            shotPrefs.remove("startD");
        }
        if (oldThreshold != 255 || oldYear > 0) {
            (void)config.save();
        }

        shotPrefs.end();
        LOGF(INFO, "Shot counters loaded from NVS: total=%u, sinceBF=%u, bfCount=%u",
             shotsTotal, shotsSinceBF, backflushCount);
    }

    Wire.begin();

    if (config.get<bool>("hardware.oled.enabled")) {
        switch (config.get<int>("hardware.oled.type")) {
            case 0:
                u8g2 = new U8G2_SH1106_128X64_NONAME_F_HW_I2C(U8G2_R0, U8X8_PIN_NONE, PIN_I2CSCL, PIN_I2CSDA);  // e.g. 1.3"
                break;
            case 1:
                u8g2 = new U8G2_SSD1306_128X64_NONAME_F_HW_I2C(U8G2_R0, U8X8_PIN_NONE, PIN_I2CSCL, PIN_I2CSDA); // e.g. 0.96"
                break;
            default:
                break;
        }

        if (u8g2 != nullptr) {
            if (const int i2cAddress = config.get<int>("hardware.oled.i2c_address"); i2cAddress == 0) {
                u8g2->setI2CAddress(0x3C * 2);
            }
            else {
                u8g2->setI2CAddress(0x3D * 2);
            }

            u8g2->begin();
            u8g2->clearBuffer();

            u8g2_prepare();

            initLangStrings(config);

            const int templateId = config.get<int>("display.template");
            DisplayTemplateManager::initializeDisplay(templateId);

            if (u8g2->getUTF8Width(sysVersion) > u8g2->getDisplayWidth()) {
                displayLogo(String("Version ") + String(sysVersion), true);
            }
            else {
                displayLogo(String("Version ") + '\n' + String(sysVersion), true);
            }
        }
        else {
            LOG(ERROR, "Error initializing the display!");
            config.set<bool>("hardware.oled.enabled", false);
        }
    }

    // Calculate derived values
    aggKi = aggTn > 0 ? aggKp / aggTn : 0;
    aggKd = aggTv * aggKp;
    aggbKi = aggbTn > 0 ? aggbKp / aggbTn : 0;
    aggbKd = aggbTv * aggbKp;

    initTimer1();

    heaterRelayPin = new GPIOPin(PIN_HEATER, GPIOPin::OUT);
    const auto heaterTriggerType = static_cast<Relay::TriggerType>(config.get<int>("hardware.relays.heater.trigger_type"));
    heaterRelay = new Relay(*heaterRelayPin, heaterTriggerType);
    heaterRelay->off();

    valveRelayPin = new GPIOPin(PIN_VALVE, GPIOPin::OUT);
    const auto valveTriggerType = static_cast<Relay::TriggerType>(config.get<int>("hardware.relays.valve.trigger_type"));
    valveRelay = new Relay(*valveRelayPin, valveTriggerType);
    valveRelay->off();

    pumpRelayPin = new GPIOPin(PIN_PUMP, GPIOPin::OUT);
    const auto pumpTriggerType = static_cast<Relay::TriggerType>(config.get<int>("hardware.relays.pump.trigger_type"));
    pumpRelay = new Relay(*pumpRelayPin, pumpTriggerType);
    pumpRelay->off();

    if (config.get<bool>("hardware.switches.power.enabled")) {
        const auto type = static_cast<Switch::Type>(config.get<int>("hardware.switches.power.type"));
        const auto mode = static_cast<Switch::Mode>(config.get<int>("hardware.switches.power.mode"));
        powerSwitch = new IOSwitch(PIN_POWERSWITCH, GPIOPin::IN_HARDWARE, type, mode, mode);
    }

    if (config.get<bool>("hardware.switches.steam.enabled")) {
        const auto type = static_cast<Switch::Type>(config.get<int>("hardware.switches.steam.type"));
        const auto mode = static_cast<Switch::Mode>(config.get<int>("hardware.switches.steam.mode"));
        steamSwitch = new IOSwitch(PIN_STEAMSWITCH, GPIOPin::IN_HARDWARE, type, mode, mode);
    }

    if (config.get<bool>("hardware.switches.brew.enabled")) {
        const auto type = static_cast<Switch::Type>(config.get<int>("hardware.switches.brew.type"));
        const auto mode = static_cast<Switch::Mode>(config.get<int>("hardware.switches.brew.mode"));
        brewSwitch = new IOSwitch(PIN_BREWSWITCH, GPIOPin::IN_HARDWARE, type, mode, mode);
    }

    if (config.get<bool>("hardware.switches.hot_water.enabled")) {
        const auto type = static_cast<Switch::Type>(config.get<int>("hardware.switches.hot_water.type"));
        const auto mode = static_cast<Switch::Mode>(config.get<int>("hardware.switches.hot_water.mode"));
        hotWaterSwitch = new IOSwitch(PIN_WATERSWITCH, GPIOPin::IN_HARDWARE, type, mode, mode);
    }

    if (config.get<int>("hardware.leds.type") != 1) {  // Skip StandardLEDs when using WS2812
        if (config.get<bool>("hardware.leds.status.enabled")) {
            const bool inverted = config.get<bool>("hardware.leds.status.inverted");
            statusLedPin = new GPIOPin(PIN_STATUSLED, GPIOPin::OUT);
            statusLed = new StandardLED(*statusLedPin, inverted);
            statusLed->turnOff();
        }

        if (config.get<bool>("hardware.leds.brew.enabled")) {
            const bool inverted = config.get<bool>("hardware.leds.brew.inverted");
            brewLedPin = new GPIOPin(PIN_BREWLED, GPIOPin::OUT);
            brewLed = new StandardLED(*brewLedPin, inverted);
            brewLed->turnOff();
        }
        if (config.get<bool>("hardware.leds.steam.enabled")) {
            const bool inverted = config.get<bool>("hardware.leds.steam.inverted");
            steamLedPin = new GPIOPin(PIN_STEAMLED, GPIOPin::OUT);
            steamLed = new StandardLED(*steamLedPin, inverted);
            steamLed->turnOff();
        }
    }

    // NeoPixel WS2812 LED initialization
    if (config.get<int>("hardware.leds.type") == 1) {  // 1=WS2812
        FastLED.addLeds<NEOPIXEL, PIN_STATUSLED>(leds, NUM_LEDS);
        FastLED.addLeds<NEOPIXEL, PIN_CUPLED>(CupLeds, NUM_LEDS_CUP);
        FastLED.setTemperature(Candle);
        FastLED.clear();
        FastLED.show();
    }

    if (config.get<bool>("hardware.sensors.watertank.enabled")) {
        const auto mode = static_cast<Switch::Mode>(config.get<int>("hardware.sensors.watertank.mode"));
        waterTankSensor = new IOSwitch(PIN_WATERTANKSENSOR, (mode == Switch::NORMALLY_OPEN ? GPIOPin::IN_PULLDOWN : GPIOPin::IN_PULLUP), Switch::TOGGLE, mode, !mode);
    }

    if (!config.get<bool>("system.offline_mode")) { // WiFi Mode
        wiFiSetup();
        serverSetup();

        // OTA Updates
        if (WiFi.status() == WL_CONNECTED) {
            otaPass = config.get<String>("system.ota_password");
            ArduinoOTA.setHostname(hostname.c_str()); //  Device name for OTA
            ArduinoOTA.setPassword(otaPass.c_str());  //  Password for OTA
            ArduinoOTA.begin();
        }

        setupMqtt();

        if (mqtt_enabled) {
            // Editable values reported to MQTT
            mqttVars["pidON"] = "pid.enabled";
            mqttVars["brewSetpoint"] = "brew.setpoint";
            mqttVars["brewTempOffset"] = "brew.temp_offset";
            mqttVars["steamON"] = "STEAM_MODE";
            mqttVars["steamSetpoint"] = "steam.setpoint";
            mqttVars["pidUsePonM"] = "pid.use_ponm";
            mqttVars["aggKp"] = "pid.regular.kp";
            mqttVars["aggTn"] = "pid.regular.tn";
            mqttVars["aggTv"] = "pid.regular.tv";
            mqttVars["aggIMax"] = "pid.regular.i_max";
            mqttVars["steamKp"] = "pid.steam.kp";
            mqttVars["standbyModeOn"] = "standby.enabled";

            // Shot counter sensors first (rarely change, need to get published)
            mqttSensors["shotsTotal"] = [] { return (double)shotsTotal; };
            mqttSensors["shotsSinceBF"] = [] { return (double)shotsSinceBF; };
            mqttSensors["backflushCount"] = [] { return (double)backflushCount; };
            mqttSensors["bfThreshold"] = [] { return (double)bfThreshold; };
            mqttSensors["bfDue"] = [] { return (shotsSinceBF > bfThreshold) ? 1.0 : 0.0; };

            // PID values (rarely change)
            mqttSensors["currentKp"] = [] { return bPID.GetKp(); };
            mqttSensors["currentKi"] = [] { return bPID.GetKi(); };
            mqttSensors["currentKd"] = [] { return bPID.GetKd(); };

            // Frequently changing values last
            mqttSensors["machineState"] = [] { return machineState; };
            mqttSensors["temperature"] = [] { return temperature; };
            mqttSensors["heaterPower"] = [] { return pidOutput / 10; };
            mqttSensors["standbyModeTimeRemaining"] = [] { return standbyModeRemainingTimeMillis / 1000; };

            // Shot counter editable values (config.json-backed, via mqttVars publish loop)
            mqttVars["bfReminderThreshold"] = "bf_reminder_threshold";
            mqttVars["shotsStartYear"] = "start_date_year";
            mqttVars["shotsStartMonth"] = "start_date_month";
            mqttVars["shotsStartDay"] = "start_date_day";

            if (config.get<bool>("hardware.switches.brew.enabled")) {
                mqttVars["aggbKp"] = "pid.bd.kp";
                mqttVars["aggbTn"] = "pid.bd.tn";
                mqttVars["aggbTv"] = "pid.bd.tv";
                mqttVars["pidUseBD"] = "pid.bd.enabled";
                mqttVars["brewPidDelay"] = "brew.pid_delay";
                mqttSensors["currBrewTime"] = [] { return currBrewTime / 1000; };
                mqttVars["targetBrewTime"] = "brew.by_time.target_time";
                mqttVars["preinfusion"] = "brew.pre_infusion.time";
                mqttVars["preinfusionPause"] = "brew.pre_infusion.pause";
                mqttVars["backflushOn"] = "BACKFLUSH_ON";
                mqttVars["backflushCycles"] = "backflush.cycles";
                mqttVars["backflushFillTime"] = "backflush.fill_time";
                mqttVars["backflushFlushTime"] = "backflush.flush_time";
            }

            if (config.get<bool>("hardware.sensors.scale.enabled")) {
                if (config.get<bool>("brew.mode") == 1) {
                    mqttVars["targetBrewWeight"] = "brew.by_weight.target_weight";
                }

                mqttVars["scaleCalibration"] = "hardware.sensors.scale.calibration";

                if (config.get<int>("hardware.sensors.scale.type") == 0) {
                    mqttVars["scale2Calibration"] = "hardware.sensors.scale.calibration2";
                }

                mqttVars["scaleKnownWeight"] = "hardware.sensors.scale.known_weight";
                mqttVars["scaleTareOn"] = "TARE_ON";
                mqttVars["scaleCalibrationOn"] = "CALIBRATION_ON";

                mqttSensors["currReadingWeight"] = [] { return currReadingWeight; };
                mqttSensors["currBrewWeight"] = [] { return currBrewWeight; };
            }

            if (config.get<bool>("hardware.sensors.pressure.enabled")) {
                mqttSensors["pressure"] = [] { return inputPressureFilter; };
            }

            snprintf(topic_will, sizeof(topic_will), "%s%s/%s", mqtt_topic_prefix.c_str(), hostname.c_str(), "status");
            snprintf(topic_set, sizeof(topic_set), "%s%s/+/%s", mqtt_topic_prefix.c_str(), hostname.c_str(), "set");
            mqtt.setServer(mqtt_server_ip.c_str(), mqtt_server_port);
            mqtt.setCallback(mqtt_callback);

            checkMQTT();

            if (mqtt_hassio_enabled) {
                sendHASSIODiscoveryMsg();
            }
        }
    }
    else {
        wm.disconnect();
        setRuntimePidState(true);
        delay(2000);
        initOfflineMode();
        serverSetup();
    }

    // Start the logger
    Logger::begin();
    int level = ParameterRegistry::getInstance().getParameterById("system.log_level")->getValueAs<int>();
    Logger::setLevel(static_cast<Logger::Level>(level));

    // Initialize PID controller
    bPID.SetSampleTime(windowSize);
    bPID.SetOutputLimits(0, windowSize);
    bPID.SetIntegratorLimits(0, AGGIMAX);
    bPID.SetSmoothingFactor(emaFactor);
    bPID.SetMode(AUTOMATIC);

    const int tempSensorType = config.get<int>("hardware.sensors.temperature.type");

    if (tempSensorType == 0) {
        tempSensor = new TempSensorTSIC(PIN_TEMPSENSOR);
    }
    else if (tempSensorType == 1) {
        tempSensor = new TempSensorDallas(PIN_TEMPSENSOR);
    }

    if (tempSensor != nullptr) {
        temperature = tempSensor->getCurrentTemperature();
        temperature -= brewTempOffset;
    }

    // Initialisation MUST be at the very end of the init(), otherwise the
    // time comparision in loop() will have a big offset
    unsigned long currentTime = millis();
    previousMillistemp = currentTime;
    windowStartTime = currentTime;
    previousMillisMQTT = currentTime;
    lastMQTTConnectionAttempt = currentTime;
    previousMillisTimer = currentTime;

    // Init Scale
    if (config.get<bool>("hardware.sensors.scale.enabled")) {
        initScale();
    }

    if (config.get<bool>("hardware.sensors.pressure.enabled")) {
        previousMillisPressure = currentTime;
    }

    if (u8g2 != nullptr) {
        if (!(config.get<bool>("hardware.sensors.scale.enabled") && config.get<int>("hardware.sensors.scale.type") < 2)) {
            delay(2000); // add delay if not hx711 to give time to display IP address
        }
    }

    setupDone = true;

    enableTimer1();

    double fsUsage = ((double)LittleFS.usedBytes() / LittleFS.totalBytes()) * 100;
    LOGF(INFO, "LittleFS: %d%% (used %ld bytes from %ld bytes)", (int)ceil(fsUsage), LittleFS.usedBytes(), LittleFS.totalBytes());

    systemInitialized = true;

    // For momentary switches, start in normal operation mode
    if (config.get<bool>("hardware.switches.power.enabled") && config.get<int>("hardware.switches.power.type") == Switch::MOMENTARY) {
        machineState = kPidNormal;
        setRuntimePidState(true);
    }

    // For toggle switches, force PidOn to switch state mode
    if (config.get<bool>("hardware.switches.power.enabled") && config.get<int>("hardware.switches.power.type") == Switch::TOGGLE) {
        if (powerSwitch->isPressed()) {
            setRuntimePidState(true);
            machineState = kPidNormal;
        }
        else {
            setRuntimePidState(false);
            machineState = kPidDisabled;
        }
    }
}

void loop() {
    // Accept potential connections for remote logging
    Logger::update();

    // Update water tank sensor
    loopWaterTank();

    // Update PID settings & machine state
    loopPid();

    // Update shot counters based on state transitions
    updateShotCounters();

    // Update LED output based on machine state
    loopLED();

    // print timing related data to check what is causing stutters
    debugTimingLoop();

    // Handle automatic config save
    ParameterRegistry::getInstance().processPeriodicSave();
}

void loopPid() {

    // Update the temperature:
    temperatureUpdateRunning = false;

    if (tempSensor != nullptr) {
        temperature = tempSensor->getCurrentTemperature();

        if (machineState != kSteam) {
            temperature -= brewTempOffset;
        }
    }

    static bool wifiWasConnected = false;

    // Periodic diagnostics (WiFi/MQTT state) — visible via the telnet logger
    static unsigned long lastDiagLog = 0;
    if (millis() - lastDiagLog > 30000) {
        lastDiagLog = millis();
        LOGF(INFO, "DIAG wifi=%d rssi=%d strength=%d offline=%d mqttEnabled=%d mqttConnected=%d heap=%u",
             (int)WiFi.status(), (int)WiFi.RSSI(), getSignalStrength(), (int)offlineMode,
             (int)mqtt_enabled, (int)mqtt.connected(), (unsigned)ESP.getFreeHeap());
    }

    // Only do Wifi stuff, if Wifi is connected
    if (WiFi.status() == WL_CONNECTED && !offlineMode) {

        if (wifiWasConnected == false) {
            LOG(INFO, "WiFi Connected");
            wifiWasConnected = true;
        }

        if (mqtt_enabled) {
            mqttUpdateRunning = false;

            // Always allow reconnects — a weak signal must not block MQTT recovery
            checkMQTT();

            // Publish whenever MQTT is connected — a weak signal (strength 1) must not
            // stop the data flow; writeSysParamsToMQTT checks the connection itself
            if (!displayBufferReady && !temperatureUpdateRunning) {
                writeSysParamsToMQTT(true); // Continue on error
            }

            static unsigned long lastRssiLog = 0;
            if (millis() - lastRssiLog > 60000) {
                lastRssiLog = millis();
                LOGF(INFO, "WiFi RSSI: %d dBm (strength %d)", (int)WiFi.RSSI(), getSignalStrength());
            }

            hassioUpdateRunning = false;

            if (mqtt.connected() == 1) {
                mqtt.loop();
                previousMqttConnection = millis();

                if (mqtt_hassio_enabled) {
                    // resend discovery messages if not during a main function and MQTT has been disconnected but has now reconnected, or if last send failed
                    if (!(machineState >= kBrew && machineState <= kBackflush) && ((!mqtt_was_connected || hassioFailed) && !displayBufferReady && !temperatureUpdateRunning)) {
                        hassioDiscoveryTimer();
                    }
                }

                mqtt_was_connected = true;
            }
            // Supress debug messages until we have a connection etablished
            else if (mqtt_was_connected) {
                LOG(INFO, "MQTT disconnected");
                mqtt_was_connected = false;
            }
        }

        ArduinoOTA.handle(); // For OTA

        // Disable interrupt if OTA is starting, otherwise it will not work
        ArduinoOTA.onStart([]() {
            disableTimer1();
            heaterRelay->off();
        });

        ArduinoOTA.onError([](ota_error_t error) { enableTimer1(); });

        // Enable interrupts if OTA is finished
        ArduinoOTA.onEnd([]() { enableTimer1(); });

        wifiReconnects = 0; // reset wifi reconnects if connected
    }
    else {
        wifiWasConnected = false;
        checkWifi();
    }

    testEmergencyStop(); // test if temp is too high
    bPID.Compute();      // the variable pidOutput now has new values from PID (will be written to heater pin in ISR.cpp)

    websiteUpdateRunning = false;

    // refresh website if loop does not have anoth long running process already
    if (((millis() - lastTempEvent) > tempEventInterval) && (!mqttUpdateRunning && !hassioUpdateRunning && !displayBufferReady && !temperatureUpdateRunning)) {
        websiteUpdateRunning = true;

        // send temperatures to website endpoint
        sendTempEvent(temperature, brewSetpoint, pidOutput / 10); // pidOutput is promill, so /10 to get percent value

        lastTempEvent = millis();

        if (pidON) {
            LOGF(TRACE, "Current PID mode: %s", bPID.GetPonE() ? "PonE" : "PonM");

            // P-Part
            LOGF(TRACE, "Current PID input error: %f", bPID.GetInputError());
            LOGF(TRACE, "Current PID P part: %f", bPID.GetLastPPart());
            LOGF(TRACE, "Current PID kP: %f", bPID.GetKp());
            // I-Part
            LOGF(TRACE, "Current PID I sum: %f", bPID.GetLastIPart());
            LOGF(TRACE, "Current PID kI: %f", bPID.GetKi());
            // D-Part
            LOGF(TRACE, "Current PID diff'd input: %f", bPID.GetDeltaInput());
            LOGF(TRACE, "Current PID D part: %f", bPID.GetLastDPart());
            LOGF(TRACE, "Current PID kD: %f", bPID.GetKd());
            // Combined PID output
            LOGF(TRACE, "Current PID Output: %f", pidOutput);
            LOGF(TRACE, "Current Machinestate: %s", machinestateEnumToString(machineState));
            // Brew
            LOGF(TRACE, "currBrewTime %f", currBrewTime);
            LOGF(TRACE, "Brew detected %i", checkBrewActive());
            LOGF(TRACE, "brewPidDisabled %i", brewPidDisabled);
        }
    }

    if (scale) {
        checkWeight();    // Check Weight Scale in the loop
        shotTimerScale(); // Calculation of weight of shot while brew is running
    }

    if (config.get<bool>("hardware.sensors.pressure.enabled")) {
        if (const unsigned long currentMillisPressure = millis(); currentMillisPressure - previousMillisPressure >= intervalPressure) {
            previousMillisPressure = currentMillisPressure;
            inputPressure = measurePressure();
            inputPressureFilter = filterPressureValue(inputPressure);
        }
    }

    checkSteamSwitch();
    checkPowerSwitch();

    // set setpoint depending on steam or brew mode
    if (steamON == 1) {
        setpoint = steamSetpoint;
    }
    else if (steamON == 0) {
        setpoint = brewSetpoint;
    }

    updateStandbyTimer();
    handleMachineState();
    hotWaterHandler();
    valveSafetyShutdownCheck();
    testTimer();

    if (config.get<bool>("hardware.switches.brew.enabled")) {
        shouldDisplayBrewTimer();
    }

    displayUpdateRunning = false;

    if (u8g2 != nullptr) {

        // update display on loops that have not had other major tasks running, if blocked it will send in the next loop (average 0.5ms)
        if ((!websiteUpdateRunning && !mqttUpdateRunning && !hassioUpdateRunning && !temperatureUpdateRunning) || (millis() - lastDisplayUpdate > 500)) {

            if (standbyModeRemainingTimeDisplayOffMillis > 0) {

                // displayUpdateRunning currently doesn't block anything as it is near the end of the loop, but if this code block moves it can be used to block other processes
                // sendBuffer() takes around 35ms so it flags that it has happened
                if (displayBufferReady) {
                    u8g2->sendBuffer();
                    displayBufferReady = false;
                    displayUpdateRunning = true;
                }
                else {
                    printDisplayTimer();

                    if (millis() - lastDisplayUpdate > 500) {
                        u8g2->sendBuffer();
                        displayBufferReady = false;
                        displayUpdateRunning = true;
                    }
                }
            }
            lastDisplayUpdate = millis();
        }
    }

    // Check if PID should run or not. If not, set to manual and force output to zero
    if (machineState == kPidDisabled || machineState == kWaterTankEmpty || machineState == kSensorError || machineState == kEmergencyStop || machineState == kStandby || machineState == kBackflush || brewPidDisabled) {
        if (bPID.GetMode() == 1) {
            // Force PID shutdown
            bPID.SetMode(0);
            pidOutput = 0;
            heaterRelay->off();
        }
    }
    else { // no sensorerror, no pid off or no Emergency Stop
        if (bPID.GetMode() == 0) {
            bPID.SetMode(1);
        }
    }

    // Regular PID operation
    if (machineState == kPidNormal) {
        setPIDTunings(usePonM);
    }

    // Brew PID
    if (machineState == kBrew) {
        if (brewPidDelay > 0 && currBrewTime > 0 && currBrewTime < brewPidDelay * 1000) {
            // disable PID for brewPidDelay seconds, enable PID again with new tunings after that
            if (!brewPidDisabled) {
                brewPidDisabled = true;
                bPID.SetMode(MANUAL);
                pidOutput = 0;
                heaterRelay->off();
                LOGF(DEBUG, "disabled PID, waiting for %.0f seconds before enabling PID again", brewPidDelay);
            }
        }
        else {
            if (brewPidDisabled) {
                // enable PID again
                bPID.SetMode(AUTOMATIC);
                brewPidDisabled = false;
                LOGF(DEBUG, "Enabled PID again after %.0f seconds of brew pid delay", brewPidDelay);
            }

            if (useBDPID) {
                setBDPIDTunings();
            }
            else {
                setPIDTunings(usePonM);
            }
        }
    }
    // Reset brewPidDisabled if brew was aborted
    if (machineState != kBrew && brewPidDisabled) {
        // enable PID again
        bPID.SetMode(AUTOMATIC);
        brewPidDisabled = false;
        LOG(DEBUG, "Enabled PID again after brew was manually stopped");
    }

    // Steam on
    if (machineState == kSteam) {
        if (lastmachinestatepid != machineState) {
            LOGF(DEBUG, "new PID-Values: P=%.1f  I=%.1f  D=%.1f", 150.0, 0.0, 0.0);
            lastmachinestatepid = machineState;
        }

        bPID.SetTunings(steamKp, 0, 0, 1);
    }
}

void setCupLight(CRGB color) {
    for (size_t i = 0; i < NUM_LEDS_CUP; i++) {
        CupLeds[i] = color;
    }
}

void handleStandardLED() {
    if (pidON == 0) {
        if (statusLed) statusLed->turnOff();
        if (brewLed) brewLed->turnOff();
        return;
    }

    if (machineState == kSensorError || machineState == kEmergencyStop) {
        static bool toggle = false;
        if (toggle) {
            if (statusLed) statusLed->turnOn();
            if (brewLed) brewLed->turnOn();
        } else {
            if (statusLed) statusLed->turnOff();
            if (brewLed) brewLed->turnOff();
        }
        toggle = !toggle;
        return;
    }

    bool tempReady = ((machineState == kPidNormal || machineState == kBrew) && (fabs(temperature - setpoint) < 1.0)) ||
                     (machineState == kSteam && temperature > steamSetpoint - 2);

    if (statusLed) {
        if (tempReady) statusLed->turnOn(); else statusLed->turnOff();
    }

    if (brewLed) {
        brewLed->setGPIOState((machineState == kBrew) || (isrCounter < 500 && (machineState == kManualFlush || (machineState == kBackflush && currBackflushState != kBackflushIdle))));
    }

    if (steamLed) {
        steamLed->setGPIOState(machineState == kSteam);
    }
}

void updateShotCounters() {
    static MachineState lastCounterState = kInit;
    static double lastBrewDuration = 0;

    // Snapshot brew duration while brewing — currBrewTime may be reset
    // by handleMachineState() before this function detects the transition
    if (machineState == kBrew && lastCounterState == kBrew) {
        lastBrewDuration = currBrewTime;
    }

    // Count a normally completed backflush cycle (the mode may stay on for further cycles)
    if (backflushCycleCompleted) {
        backflushCycleCompleted = false;
        shotsSinceBF = 0;
        backflushCount++;
        shotPrefs.begin("shotcounters", false);
        shotPrefs.putUInt("sinceBF", 0);
        shotPrefs.putUInt("bfCount", backflushCount);
        shotPrefs.end();
        LOGF(INFO, "Backflush counted: sinceBF reset, total BF=%u", backflushCount);
    }

    // Detect state transitions
    if (lastCounterState != machineState) {

        // Brew ended
        if (lastCounterState == kBrew) {
            double brewDuration = lastBrewDuration;
            if (brewDuration > 5000) {  // 5s minimum to filter flushes
                shotsTotal++;
                shotsSinceBF++;
                shotPrefs.begin("shotcounters", false);
                shotPrefs.putUInt("total", shotsTotal);
                shotPrefs.putUInt("sinceBF", shotsSinceBF);
                shotPrefs.end();
                LOGF(INFO, "Shot counted: total=%u, sinceBF=%u", shotsTotal, shotsSinceBF);
            }
        }

    }

    lastCounterState = machineState;
}

CRGB powerLedBaseColor(MachineState state) {
    // Single source of truth for the power LED colour of a given machine state.
    // Hold-window preview, fade-out and normal operation all derive from this.
    if (state == kSteam) {
        return CRGB::OrangeRed;
    }
    if (state == kBackflush) {
        return CRGB::Teal;
    }
    if (state == kSensorError || state == kEmergencyStop) {
        return CRGB::Red;
    }
    if (shotsSinceBF > bfThreshold) {
        return CRGB(255, 255, 0); // maintenance due
    }
    return CRGB::Green;
}

void handleWS2812() {
    const unsigned long now = millis();

    // State the power LED reflects: during the hold window it previews the target state,
    // otherwise it follows the real machine state.
    MachineState ledState = machineState;
    if (ledFeedbackType == 3 && ledFeedbackEnd == 0) {
        ledState = backflushOn ? kPidNormal : kBackflush;
    }

    CRGB powerLed = powerLedBaseColor(ledState);

    // Base animations (only without an active gesture overlay)
    if (ledFeedbackType == 0) {
        if (ledState == kSteam) {
            if (temperature < steamSetpoint - 2) {
                powerLed.nscale8(beatsin8(30, 50, 255));
            }
        }
        else if (ledState == kPidNormal && shotsSinceBF > bfThreshold) {
            // Subtle pulse between green and yellow
            uint8_t pulse = beatsin8(20, 180, 255);
            powerLed = CRGB(255, pulse, 0);
        }
    }

    // Status LED Logic
    CRGB statusLed;
    if (machineState == kBackflush) {
        statusLed = CRGB::Black;
    } else if (machineState == kSensorError || machineState == kEmergencyStop) {
        statusLed = CRGB::Red;
    } else if (machineState == kBrew) {
        double value = (double)currBrewTime / 1000.0 / TARGET_BREW_TIME;
        if (value > 1.0) value = 1.0;
        statusLed.setHue((uint8_t)(85 - (90 * value)));
    } else {
        bool ready = ((machineState == kPidNormal || machineState == kBrew) && (fabs(temperature - setpoint) < 1.0)) ||
                     (machineState == kSteam && temperature > steamSetpoint - 2);
        statusLed = ready ? CRGB::Black : CRGB::White;
    }

    // LED feedback overlay for power switch gestures
    if (ledFeedbackType == 2) {
        // Reboot warning: soft red breathing (40%..100%, 2 s cycle)
        const unsigned long elapsed = now - ledFeedbackStart;
        uint8_t breath = (uint8_t)(102 + 153 * (0.5f - 0.5f * cosf(2.0f * PI * (float)elapsed / 2000.0f)));
        powerLed = CRGB::Red;
        powerLed.nscale8(breath);
    }
    else if (ledFeedbackType == 3) {
        // Backflush gesture: breathe in the colour of the state the LED represents
        // (target state while the window is held, new state while fading out)
        const bool fadingOut = (ledFeedbackEnd != 0);
        if (fadingOut && now >= ledFeedbackEnd) {
            ledFeedbackType = 0;
            ledFeedbackEnd = 0;
        }
        else {
            const unsigned long elapsed = now - ledFeedbackStart;
            uint8_t breath = (uint8_t)(51 + 204 * (0.5f - 0.5f * cosf(2.0f * PI * (float)elapsed / 1200.0f)));

            if (fadingOut) {
                // settle at full brightness when the fade-out ends
                unsigned long fadeElapsed = now - (ledFeedbackEnd - 2500);
                if (fadeElapsed > 2500) {
                    fadeElapsed = 2500;
                }
                breath = (uint8_t)((float)breath + (float)(255 - breath) * (float)fadeElapsed / 2500.0f);
            }
            else if (elapsed < 1500) {
                // Subtle white glow on the status LED when the window opens (max 20%)
                uint8_t glow = (uint8_t)(51 * (0.5f - 0.5f * cosf(2.0f * PI * (float)elapsed / 1500.0f)));
                statusLed = CRGB(255, 255, 255);
                statusLed.nscale8(glow);
            }

            powerLed.nscale8(breath);
        }
    }
    else if (ledFeedbackType == 4) {
        // Window closed without toggling: glide back to the current state colour
        const unsigned long elapsed = now - ledFeedbackStart;
        if (elapsed >= 300) {
            ledFeedbackType = 0;
        } else {
            CRGB from = powerLedBaseColor(backflushOn ? kPidNormal : kBackflush);
            CRGB to = powerLedBaseColor(machineState);
            powerLed = blend(from, to, (uint8_t)(elapsed * 255 / 300));
        }
    }

    // --- CupLight Animation (Traveling Fill) ---
    static float cupFillLevel = 0.0f;
    static bool cupAnimActive = false;
    static bool cupAnimForward = true;
    static bool wasPidOn = false;
    static bool firstCupRun = true;
    const float fillSpeed = 4.0f;
    static unsigned long lastAnimTick = 0;

    if (firstCupRun) {
        wasPidOn = pidON;
        cupFillLevel = pidON ? (float)NUM_LEDS_CUP : 0.0f;
        firstCupRun = false;
    }

    // Detect pidON transition
    if (pidON && !wasPidOn) {
        cupAnimActive = true;
        cupAnimForward = true;
        cupFillLevel = 0.0f;
        lastAnimTick = 0;
    } else if (!pidON && wasPidOn) {
        cupAnimActive = true;
        cupAnimForward = false;
        cupFillLevel = (float)NUM_LEDS_CUP;
        lastAnimTick = 0;
    }
    wasPidOn = pidON;

    // Advance fill level by delta time
    if (cupAnimActive) {
        if (lastAnimTick == 0) lastAnimTick = now;
        float dt = (float)(now - lastAnimTick) / 1000.0f;
        lastAnimTick = now;

        if (cupAnimForward) {
            cupFillLevel += fillSpeed * dt;
            if (cupFillLevel >= NUM_LEDS_CUP) {
                cupFillLevel = (float)NUM_LEDS_CUP;
                cupAnimActive = false;
            }
        } else {
            cupFillLevel -= fillSpeed * dt;
            if (cupFillLevel <= 0.0f) {
                cupFillLevel = 0.0f;
                cupAnimActive = false;
            }
        }
    }

    // Render CupLeds
    if (!pidON && !cupAnimActive) {
        FastLED.clear();
        FastLED.show();
        return;
    }

    for (size_t i = 0; i < NUM_LEDS_CUP; i++) {
        float frac = cupFillLevel - (float)i;
        if (frac <= 0.0f) {
            CupLeds[i] = CRGB::Black;
        } else if (frac >= 1.0f) {
            // Subtle warm-to-white gradient: bottom slightly warm, top pure white
            uint8_t t = (i * 255) / (NUM_LEDS_CUP - 1);
            uint8_t gg = 185 + (70 * t) / 255;
            uint8_t bb = 80 + (175 * t) / 255;
            CupLeds[i] = CRGB(255, gg, bb);
        } else {
            // Partially lit: scale the warm-white color by frac
            uint8_t t = (i * 255) / (NUM_LEDS_CUP - 1);
            uint8_t scale = (uint8_t)(frac * 255.0f);
            uint8_t gg = (uint8_t)(((unsigned)(185 + (70 * t) / 255) * scale) / 255);
            uint8_t bb = (uint8_t)(((unsigned)(80 + (175 * t) / 255) * scale) / 255);
            CupLeds[i] = CRGB(scale, gg, bb);
        }
    }

    // When machine is off, force main LEDs to black immediately
    // (CupLight animation still runs its traveling-fill-down).
    // The reboot warning must stay visible even in standby.
    if (!pidON && ledFeedbackType != 2) {
        powerLed = CRGB::Black;
        statusLed = CRGB::Black;
    }
    // Apply to main LEDs
    leds[POWER_LED] = powerLed;
    leds[STATUS_LED] = statusLed;
    leds[POWER_LED].nscale8(BRIGHTNESS);
    leds[STATUS_LED].nscale8(BRIGHTNESS);

    FastLED.setTemperature(Candle);
    FastLED.show();
}

void loopLED() {
    // Throttle LED updates to ~20Hz
    static unsigned long lastUpdate = 0;
    if (millis() - lastUpdate < 50) return;
    lastUpdate = millis();

    if (config.get<int>("hardware.leds.type") == 1) {  // 1=WS2812
        handleWS2812();
    } else {
        handleStandardLED();
    }
}

void checkWaterTank() {
    if (!config.get<bool>("hardware.sensors.watertank.enabled") || waterTankSensor == nullptr) {
        return;
    }

    if (const bool isWaterDetected = waterTankSensor->isPressed(); isWaterDetected && !waterTankFull) {
        waterTankFull = true;
        LOG(INFO, "Water tank full");
    }
    else if (!isWaterDetected && waterTankFull) {
        waterTankFull = false;
        LOG(WARNING, "Water tank empty");
    }
}

void setRuntimePidState(const bool enabled) {
    pidON = enabled ? 1 : 0;
    config.set<bool>("pid.enabled", enabled);
}

void setSteamMode(bool steamMode) {
    steamON = steamMode;

    if (steamON) {
        steamFirstON = true;
    }

    if (!steamON) {
        steamFirstON = false;
    }
}

/**
 * @brief Safely shutdown machine operations
 * Turns off pump, valve, and heater regardless of current state
 */
void performSafeShutdown() {
    setRuntimePidState(false);

    heaterRelay->off();
    pumpRelay->off();
    valveRelay->off();

    // Reset all brew-related states
    if (currBrewState != kBrewIdle) {
        LOG(INFO, "Stopping active brew");
        currBrewState = kBrewIdle;
        currBrewSwitchState = kBrewSwitchIdle;
        currBrewTime = 0;
        startingTime = 0;
        brewSwitchWasOff = false;
    }

    // Reset manual flush states
    if (currManualFlushState != kManualFlushIdle) {
        LOG(INFO, "Stopping manual group head flush");
        currManualFlushState = kManualFlushIdle;
        currBrewSwitchState = kBrewSwitchIdle;
        currBrewTime = 0;
        startingTime = 0;
    }

    // Reset backflush state
    if (currBackflushState != kBackflushIdle) {
        LOG(INFO, "Stopping active backflush");
        currBackflushState = kBackflushIdle;
        currBackflushCycles = 1;
    }

    // Reset hot water state
    if (currHotWaterState != kHotWaterIdle) {
        LOG(INFO, "Stopping hot water draw");
        currHotWaterState = kHotWaterIdle;
        currHotWaterSwitchState = kHotWaterSwitchIdle;
        currPumpOnTime = 0;
        pumpStartingTime = 0;
    }

    // Turn off steam mode if active
    if (steamON) {
        LOG(INFO, "Disabling steam mode");
        steamON = false;
        steamFirstON = false;
    }

    LOG(INFO, "Safe shutdown, all relays turned off");
}

void setPIDTunings(const bool usePonM) {
    // Prevent overwriting of brewdetection values
    // calc ki, kd
    if (aggTn != 0) {
        aggKi = aggKp / aggTn;
    }
    else {
        aggKi = 0;
    }

    aggKd = aggTv * aggKp;

    bPID.SetIntegratorLimits(0, aggIMax);

    if (lastmachinestatepid != machineState) {
        LOGF(DEBUG, "new PID-Values: P=%.1f  I=%.1f  D=%.1f", aggKp, aggKi, aggKd);
        lastmachinestatepid = machineState;
    }

    if (usePonM) {
        bPID.SetTunings(aggKp, aggKi, aggKd, P_ON_M);
    }
    else {
        bPID.SetTunings(aggKp, aggKi, aggKd, 1);
    }
}

void setBDPIDTunings() {
    // calc ki, kd
    if (aggbTn != 0) {
        aggbKi = aggbKp / aggbTn;
    }
    else {
        aggbKi = 0;
    }

    aggbKd = aggbTv * aggbKp;

    if (lastmachinestatepid != machineState) {
        LOGF(DEBUG, "new PID-Values: P=%.1f  I=%.1f  D=%.1f", aggbKp, aggbKi, aggbKd);
        lastmachinestatepid = machineState;
    }

    bPID.SetTunings(aggbKp, aggbKi, aggbKd, 1);
}
