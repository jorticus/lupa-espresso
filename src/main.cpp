#include <Arduino.h>
#include <Adafruit_MAX31865.h>
#include <TFT_eSPI.h>
#include <WiFi.h>
#include <SPIFFS.h>
#include "secrets.h"
#include "PressureTransducer.h"
#include "config.h"
#include "hardware.h"
#include "SensorSampler.h"
#include "IO.h"
#include "Debug.h"
#include "StateMachine.h"
#include "HeatControl.h"
#include "BrewControl.h"
#include "Display.h"
#include "UI.h"
#include "Net.h"
#include "OTA.h"
#include "HomeAssistant.h"
#include "Panic.h"
#include "Task.h"
#include "WebSrv.h"
#if CONFIG_ENABLE_CONTROL_API
#include "Capture.h"
#endif
#include <esp_task_wdt.h>

// NOTE: WiFiClient default timeout is 3 seconds, WDT should probably be longer than this.
const uint32_t WDT_TIMEOUT_SEC = 4;

extern SPIClass spi; // Defined in TFT_eSPI\Processors\TFT_eSPI_ESP32.c (HSPI)
extern TFT_eSPI tft; // Defined in Display.cpp

extern const char* GEN_BUILD_VERSION; // version.py

#if defined(LUPA_V1)
// MAX31865 shares SPI bus with TFT
Adafruit_MAX31865   rtd1(MAX1_CS, &spi);
Adafruit_MAX31865   rtd2(MAX2_CS, &spi);

#elif defined(LUPA_V2)
// MAX31865 on separate SPI bus (VSPI)
SPIClass spi2(VSPI);
Adafruit_MAX31865   rtd1(MAX1_CS, &spi2);
Adafruit_MAX31865   rtd2(MAX2_CS, &spi2);

#endif

PressureTransducer  pressure(PRESSURE_FULL_SCALE);


static TaskHandle_t task_core;
static TaskHandle_t task_network;
static TaskHandle_t task_ui;
static TaskHandle_t task_brew_control;
static TaskHandle_t task_display;

static bool s_failsafe = true;

using namespace Display;

bool handle_reset() {
    auto reason = esp_reset_reason();
    Debug.printf("Reset Reason: %d\n", reason);
    if (reason == ESP_RST_PANIC || 
        reason == ESP_RST_INT_WDT ||
        reason == ESP_RST_WDT ||
        reason == ESP_RST_TASK_WDT)
    {
        Debug.print("Last reset was due to ");
        switch (reason) {
            case ESP_RST_PANIC:     Debug.print("FW Panic"); break;
            case ESP_RST_INT_WDT:   Debug.print("INT WDT"); break;
            case ESP_RST_WDT:       Debug.print("WDT"); break;
            case ESP_RST_TASK_WDT:  Debug.print("Task WDT"); break;
            default:                Debug.print(reason);
        }
        Debug.println(", entering failsafe mode...");

        if (reason == ESP_RST_PANIC) {
            print_panic_buffer();
            State::setFault(State::FaultState::SoftwarePanic, "PANIC");
        }
        else {
            State::setFault(State::FaultState::SoftwarePanic, "WATCHDOG");
        }

        clear_panic_buffer();

        return true;
    }
    else {
        clear_panic_buffer();
        return false;
    }
}

static void startupBanner() {
    Debug.println();
#if defined(LUPA_V1)
    Debug.printf("---------- %s (V1) ----------\n", secrets::friendly_name);
#elif defined(LUPA_V2)
    Debug.printf("---------- %s (V2) ----------\n", secrets::friendly_name);
#else
    Debug.printf("---------- %s ----------\n", secrets::friendly_name);
#endif
    Debug.printf("Version:  %s\n", GEN_BUILD_VERSION);
    Debug.printf("Hostname: %s\n", secrets::device_name);

    Debug.println();
}

/**
 * Criticial initialization
 * Only initialize subsystems required for setting up OTA update and 
 * ensuring the system hardware is in a safe state
*/
bool initCritical() {
    Serial.begin(UART_DEBUG_BAUD);

    startupBanner();

    IO::initGpio();
    IO::initPwm();
    DebugLogger::init();

    Display::initDisplay();

    Net::initWiFi();
    OTA::initOTA();

    Serial.println("Critical init done");
    return true;
}

/**
 * Network Task (CORE 1, PRIORITY 2)
 * Handles all network connection logic.
 * Must be higher priority so it can preempt other tasks.
*/
void taskNetworkFunc(void* ctx) {
    Debug.println("Network Task Started");

    HomeAssistant::init();

    // TODO: quite memory hungry (~9KB)
    // We only have ~15KB to work with after the display buffers & MQTT subscriptions,
    // and we need around 10KB to accept an OTA update
    WebSrv::setup();

    while (true) {
        vTaskDelay(100 / portTICK_PERIOD_MS);
        Net::handle();

        if (Net::isConnected())
        {
            OTA::handle(); // May block

            DebugLogger::process();

            HomeAssistant::process();

            WebSrv::process();
        }
    }
}

/**
 * Core Task (CORE 1, PRIORITY 3) HIGH PRIORITY
 * Handles I/O, State Machine, Control Loops
*/
void taskCoreFunc(void* ctx) {
    Debug.println("Core Task Started");

    while (true) {
        vTaskDelay(1 / portTICK_PERIOD_MS);

        IO::process();

        SensorSampler::process();
        State::processState();

        if (State::getState() != State::MachineState::FirmwareUpdate &&
            State::getState() != State::MachineState::Off)
        {
            HeatControl::processControlLoop();
        }

    }
    //vTaskDelete(nullptr);
}

/**
 * Brew Control Loop Task (CORE 1, PRIORITY 4) HIGH PRIORITY
 * Highest priority loop to ensure strict timing of the control loop.
 */
void taskControlLoopFunc(void* ctx) {
    BrewControl::initControlLoop();   // must run on THIS task so notifyTick() wakes it
    Debug.println("Control Loop Task Started");

    while (true) {
        vTaskDelay(1 / portTICK_PERIOD_MS);
        BrewControl::processControlLoop();
    }
}


/**
 * Render Task (CORE 1, PRIORITY 1)
 * Handles rendering of UI.
 * Must be low priority so other tasks can preempt it.
*/
void taskRenderUiFunc(void* ctx) {
    Debug.println("Render Task Started");

    while (true) {
        taskYIELD();
        UI::render();
    }
}



void initSystem() {

    //
    // Non-critical initialization
    //

    //HomeAssistant::init();

#if CONFIG_ENABLE_CONTROL_API
    Capture::initialize();
#endif
    bool isSensorsInitialized = SensorSampler::initialize();

    HeatControl::initControlLoop();

    // // Initialize SPIFFS
    // Serial.println("Mount SPIFFS");
    // if (!SPIFFS.begin(true)) {
    //     Serial.println("Error mounting SPIFFS");
    // }
    
    // Power-on state:
    // State::setState(State::MachineState::UiTest);
    // State::setState(State::MachineState::SensorTest);
    State::setState(State::MachineState::Off);
    // State::setState(State::MachineState::Preheat);

#if 0
    // If sensors could not be initialized, indicate fault
    if (State::getState() != State::MachineState::SensorTest &&
       (!isSensorsInitialized))
    {
        State::setFault(State::FaultState::SensorFailure, "");
    }
#endif

    Serial.println("Start tasks");
    if (xTaskCreatePinnedToCore(taskCoreFunc,     "CoreTask", 3*1024, nullptr, TASK_PRIORITY_CORE,      &task_core,    CORE1) != pdPASS) {
        Debug.println("ERROR: Could not create Core Task");
    }
    if (xTaskCreatePinnedToCore(taskNetworkFunc,  "NetTask",  4*1024, nullptr, TASK_PRIORITY_NETWORK,   &task_network, CORE1) != pdPASS) {
        Debug.println("ERROR: Could not create Network Task");
    }
    if (xTaskCreatePinnedToCore(taskRenderUiFunc, "UiTask",   3*1024, nullptr, TASK_PRIORITY_UI,        &task_ui,      CORE1) != pdPASS) {
        Debug.println("ERROR: Could not create UI Task");
    }
    if (xTaskCreatePinnedToCore(taskControlLoopFunc, "BrewControl",   3*1024, nullptr, TASK_PRIORITY_BREW_CONTROL,        &task_brew_control,      CORE1) != pdPASS) {
        Debug.println("ERROR: Could not create BrewControl task");
    }

    SensorSampler::start();

    Serial.println("System init done");
}

/**
 * Main setup entrypoint
*/
void setup() {
    // Disable watchdog during init to give system time to boot.
    // The WiFi especially can take a significant amount of time to connect.
    // esp_task_wdt_init(10, false);
    // esp_task_wdt_config_t wdt = {
    //     .timeout_ms = 10000,
    //     .idle_core_mask = 1, // TODO??
    //     .trigger_panic = false
    // };
    // esp_task_wdt_init(&wdt);

    delay(1000);

    if (!initCritical()) {
        State::setFault(State::FaultState::FailsafeRecovery);
        return;
    }

    // Enter fail-safe mode if we've encountered a firmware bug,
    // before proceeding further. This allows us to recover via OTA.
    if (handle_reset()) {
        return;
    }
    // Holding power button on reset will also enter recovery mode.
    if (digitalRead(PIN_IN_POWER_BTN) == HIGH) {
        while (digitalRead(PIN_IN_POWER_BTN) == HIGH) continue;
        State::setFault(State::FaultState::FailsafeRecovery);
        return;
    }
#if defined(FAILSAFE_RECOVERY)
    // Building with this flag set will always enter recovery mode.
    State::setFault(State::FaultState::FailsafeRecovery);
    return;
#endif
    s_failsafe = false;

    initSystem();

    // Enable watchdog timer
    // Serial.println("Enable WDT");
    // esp_task_wdt_config_t wdt = {
    //     .timeout_ms = 10000,
    //     .idle_core_mask = 1, // ??
    //     .trigger_panic = false
    // };
    // wdt.timeout_ms = WDT_TIMEOUT_SEC * 1000UL;
    // wdt.trigger_panic = true;
    // esp_task_wdt_init(&wdt);
    // esp_task_wdt_add(NULL); //add current thread to WDT watch

    Debug.println("Done!");
}

/**
 * Background RTOS task (CORE 1, PRIORITY 1)
*/
void loop()
{
    // esp_task_wdt_reset();
    taskYIELD();

    // Heap monitor
    static long t_last = 0;
    static uint32_t heap_last = 0;
    if ((millis() - t_last) > 100) {
        t_last = millis();
        auto heap = esp_get_free_heap_size();
        // if (heap != heap_last) {
        //     int32_t delta = (int32_t)heap - (int32_t)heap_last;
        //     Debug.printf("HEAP: %d (%d)\n", heap, delta);
        //     heap_last = heap;
        // }

        if (heap < 1024) {
            Debug.printf("WARNING: LOW MEMORY (%d bytes)\n", heap);
            State::setFault(State::FaultState::SoftwarePanic, "OOM");
            delay(500);
            abort();
        }
    }

    // Failsafe idle loop
    // This ensures the system can continue to receive firmware updates.
    if (s_failsafe) {
        IO::process();
        Net::handle();

        if (Net::isConnected())
        {
            OTA::handle();
            DebugLogger::process();
        }

        UI::renderFailsafe();
    }
}
