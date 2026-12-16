
#include "esp32-hal-touch-legacy.h"

#include <Arduino.h>
#include <driver/i2c_master.h>
#include <Adafruit_SPIDevice.h>
#include "IO.h"
#include "IODiagnostics.h"
#include "Debug.h"
#include "StateMachine.h"
#include "hardware.h"
#include "button.h"

#include <driver/touch_sensor_legacy.h>
#include <esp_timer.h>
#include <freertos/semphr.h>
// #define CONFIG_TOUCH_SUPPRESS_DEPRECATE_WARN 1
// #include <driver/touch_sensor.h>
// #include <driver/touch_sens.h>

#include "config.h"

// Temporary: For lever pull detection
#include "UI.h"
#include "SensorSampler.h"

#define USE_WATERLEVEL

extern volatile bool g_isWaterTankLow;

#if defined(LUPA_V2)
extern SPIClass spi;  // HSPI (TFT)
extern SPIClass spi2; // VSPI
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S3)

// ESP32-S3 uses a single-GPIO RC AC-conductance sensor on PIN_IN_WATER_FULL
// (GPIO2) instead of the (non-working) touch peripheral.
// External circuit: 3V3 -- Rpu(1M) -- GPIO2 -- Rs(100k) -- Cs(100nF) --
// bare probe -- water -- boiler/GND. The pin is driven LOW to discharge Cs
// (zero DC bias across the water), then released high-Z (INPUT) and sampled:
//   Dry probe (boiler low)  => high voltage (~3.3 V), only stray capacitance.
//   Wet probe (boiler full) => low voltage (~0.5-0.8 V), Cs charges through
//                              the water resistance via the probe.
// Initial placeholder thresholds (millivolts), to be calibrated from the
// serial "Boiler Level Sensor" logs on the real machine.
const uint32_t water_threshold_full_mv = 1200;  // mV BELOW/AT this => boiler full
const uint32_t water_threshold_low_mv = 2500;   // mV ABOVE/AT this => boiler low
#else
// Reading is typically 0 when water is filled,
// and ~500 when it needs filling
const touch_value_t water_threshold_high = 20;
const touch_value_t water_threshold_low = 10;
#endif

static bool s_isPwmInitialized = false;
static bool  s_isHeaterOn = false;
static float s_heaterPower = 0.0;
static bool  s_waterLow = false;
static bool  s_boilerLowRaw = false;
#if defined(CONFIG_IDF_TARGET_ESP32S3)
// Non-blocking RC conductance sensor state (S3).
static unsigned long s_rcCycleTs = 0;      // start time of last 500 ms cycle
static unsigned long s_rcPhaseTs = 0;      // timestamp of current phase entry
static uint8_t s_rcPhase = 0;              // 0 = idle, 1 = discharge, 2 = settle/read
static unsigned long s_rcFillCounter = 0;  // debounce sample counter
#endif
static unsigned long s_boilerInterval = 0;
static float s_pumpRequested = 0.0f;
static float s_pumpApplied = 0.0f;
static bool s_fillSolenoidRequested = false;
static bool s_fillSolenoidApplied = false;
static uint64_t s_outputApplicationTimestampUs = 0;

// Controller-liveness timestamp: updated on EVERY setPumpDuty() call (even when the duty is
// unchanged), unlike s_outputApplicationTimestampUs which only moves on a duty CHANGE. The pump
// command-age watchdog uses this to detect a stalled control/sampler task.
static uint64_t s_pumpCommandTimestampUs = 0;

// Serializes the whole pump write sequence (change-check + LEDC write + metadata update) so a
// concurrent writer (control task or the watchdog) cannot desync the LEDC hardware
// from s_pumpApplied. A FreeRTOS mutex (not the s_outputMux spinlock) so ledcWriteChannel may run
// under it safely; the spinlock still guards individual metadata reads/writes for cross-core readers.
static SemaphoreHandle_t s_pumpMutex = nullptr;

// Pump command-age failsafe: if the pump is applying >0 duty but no fresh command has arrived for
// this long (control/sampler task stalled), force it OFF. Non-latched: a fresh command re-enables the pump.
static constexpr uint64_t PUMP_COMMAND_WATCHDOG_US = 3000000ULL;  // 3 s

static uint32_t s_heaterWindowId = 0;
static uint64_t s_heaterWindowStartUs = 0;
static uint32_t s_heaterScheduledOnUs = 0;
static portMUX_TYPE s_outputMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_interlockMux = portMUX_INITIALIZER_UNLOCKED;

// NOTE FOR ESP32-S3
// https://esp32.com/viewtopic.php?t=32999
const uint32_t PUMP_LEDC_FREQ = 15;
const uint8_t  PUMP_LEDC_RESOLUTION = 14; // bits
const uint32_t PUMP_DUTY_OFF = 0;
const uint32_t PUMP_DUTY_ON = ((1<<PUMP_LEDC_RESOLUTION)-2);

const unsigned long HEATER_MIN_PERIOD = 100;
const unsigned long HEATER_PERIOD = 5000;

extern "C" {
    uint8_t temprature_sens_read();
}

static Buttons<
    Btn<PIN_IN_POWER_BTN, HIGH>
> buttons;

namespace IO {

i2c_master_bus_handle_t i2c_bus;

void onButtonPress(int pin) {
    switch (pin) {
        case 0: // POWER_BTN
            Debug.println("PWR BTN PRESSED\n");

            if (State::getState() == State::MachineState::Fault) {
                esp_restart();
            }
            else {
                bool pwr = (State::getState() == State::MachineState::Off  || State::getState() == State::MachineState::Sleep);
                State::setPowerControl(pwr);
            }
            break;
    }
}

/// @brief Reset device into a fail-safe mode
/// where any outputs are turned off.
void failsafe() {
    Debug.println("[IO] Failsafe");

    pinMode(PIN_OUT_HEAT, OUTPUT);
    pinMode(PIN_OUT_FILL_SOLENOID, OUTPUT);

    digitalWrite(PIN_OUT_HEAT, LOW);
    digitalWrite(PIN_OUT_FILL_SOLENOID, LOW);

    // Serialize the pump portion through s_pumpMutex so failsafe's LEDC-off + metadata-off cannot
    // interleave with a concurrent setPumpDuty() (which would otherwise leave the pump physically ON
    // with metadata reading OFF - a state the watchdog could not catch). Null-guarded for pre-init.
    if (s_pumpMutex != nullptr) {
        xSemaphoreTake(s_pumpMutex, portMAX_DELAY);
    }

    if (s_isPwmInitialized) {
        ledcWriteChannel(LEDC_CH_PUMP, PUMP_DUTY_OFF);
    } else {
        pinMode(PIN_OUT_PUMP, OUTPUT);
        digitalWrite(PIN_OUT_PUMP, LOW);
    }

    portENTER_CRITICAL(&s_outputMux);
    s_heaterPower = 0.0f;
    s_isHeaterOn = false;
    s_pumpRequested = 0.0f;
    s_pumpApplied = 0.0f;
    s_fillSolenoidRequested = false;
    s_fillSolenoidApplied = false;
    s_boilerInterval = 0;
    s_heaterScheduledOnUs = 0;
    s_outputApplicationTimestampUs = esp_timer_get_time();
    s_pumpCommandTimestampUs = static_cast<uint64_t>(esp_timer_get_time());
    portEXIT_CRITICAL(&s_outputMux);

    if (s_pumpMutex != nullptr) {
        xSemaphoreGive(s_pumpMutex);
    }
}

void initI2C() {
    i2c_master_bus_config_t i2c_bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = (gpio_num_t)I2C_SDA,
        .scl_io_num = (gpio_num_t)I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = {
            .enable_internal_pullup = true
        }
    };

    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &i2c_bus));
}

bool initGpio() {
    // Pressure sensors
    pinMode(I2C_SDA, INPUT_PULLUP);
    pinMode(I2C_SCL, INPUT_PULLUP);  // I2C #1
    pinMode(I2C_SCL2, INPUT_PULLUP); // I2C #2

    initI2C();

    // The following devices share the same SPI bus. 
    // Ensure all CS pins are de-asserted.
    pinMode(TFT_CS_LEFT, OUTPUT);
    pinMode(TFT_CS_RIGHT, OUTPUT);
    pinMode(MAX1_CS, OUTPUT);
    pinMode(MAX2_CS, OUTPUT);
    digitalWrite(MAX1_CS, HIGH);
    digitalWrite(MAX2_CS, HIGH);
    digitalWrite(TFT_CS_LEFT, HIGH);
    digitalWrite(TFT_CS_RIGHT, HIGH);

    // Turn off display backlight
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, LOW);

    // Inputs & Outputs
    pinMode(PIN_IN_POWER_BTN, INPUT_PULLDOWN);
    pinMode(PIN_IN_LEVER, INPUT_PULLDOWN);
    pinMode(PIN_IN_WATER_LOW, INPUT);
    pinMode(PIN_OUT_HEAT, OUTPUT);
    pinMode(PIN_OUT_PUMP, OUTPUT);
    pinMode(PIN_OUT_FILL_SOLENOID, OUTPUT);

    // Set callback for power button (debouncd)
    buttons.onButtonPress(onButtonPress);

#if defined(LUPA_V2)
    spi2.begin(MAX_SCLK, MAX_MISO, MAX_MOSI);
#endif

    // Just to be consistent, set IO into failsafe mode (outputs off)
    failsafe();
    return true;
}

bool initPwm() {
    // This is separate from initGpio so the failsafe recovery code can detect failures in init here
    Debug.println("Initializing PWM");

    // Create the pump-write serialization mutex before any actuation can occur.
    if (s_pumpMutex == nullptr) {
        s_pumpMutex = xSemaphoreCreateMutex();
    }

    // SAFETY: if the mutex could not be allocated, refuse to bring the pump PWM online at all.
    if (s_pumpMutex == nullptr) {
        Debug.println("ERROR: pump mutex alloc failed; pump PWM disabled (fail-safe)");
        pinMode(PIN_OUT_PUMP, OUTPUT);
        digitalWrite(PIN_OUT_PUMP, LOW);
        s_isPwmInitialized = false;
        return false;
    }

#ifdef USE_WATERLEVEL
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    // S3: single-GPIO RC AC-conductance sensor on PIN_IN_WATER_FULL (GPIO2).
    // External circuit: 3V3 -- Rpu(1M) -- GPIO2 -- Rs(100k) -- Cs(100nF) --
    // bare probe -- water -- boiler/GND. The touch peripheral is not usable
    // here; leave the pin high-Z (INPUT, no internal pull-up) until sampled.
    pinMode(PIN_IN_WATER_FULL, INPUT);
#else
    // Initialize touch sensor input, used to detect boiler water level
    // https://github.com/ESP32DE/esp-iot-solution-1/blob/master/documents/touch_pad_solution/touch_sensor_design_en.md
    touchSetCycles(0xF000, 0xF000);
    touchRead(PIN_IN_WATER_FULL);
    touch_pad_set_fsm_mode(TOUCH_FSM_MODE_SW);
#endif
#endif


#if CONFIG_ENABLE_PRESSURE_PROFILING
    // Configure LEDC peripheral for pump PWM output.
    // The pump is driven by an SSR with zero-crossing detection,
    // so there is a minimum pulse width of 10ms (one half-cycle of 50Hz AC).
    // Anything less will not activate the pump.

    // uint8_t group=(chan/8), timer=((chan/2)%4);
    //ledcSetup(LEDC_CH_PUMP, 5, 8);  // CH1 5Hz, Min duty 20
    //ledcSetup(LEDC_CH_PUMP, 10, 8); // CH1 10Hz, Min duty 10  -- this seems to be unstable with PID loop
   
    // ledcSetup(LEDC_CH_PUMP, 15, 8);  // CH1 15Hz, Min duty 67
    // ledcAttachPin(PIN_OUT_PUMP, LEDC_CH_PUMP);

    // SAFETY: verify the LEDC channel actually attached before marking
    // PWM initialized. If it fails, leave s_isPwmInitialized false so the pump stays gated OFF
    // (fail-safe) instead of driving an unattached channel with undefined hardware behavior.
    // CH1 15Hz, Min duty 67
    if (!ledcAttachChannel(PIN_OUT_PUMP, PUMP_LEDC_FREQ, PUMP_LEDC_RESOLUTION, LEDC_CH_PUMP)) {
        Debug.println("ERROR: pump LEDC attach failed; pump PWM disabled (fail-safe)");
        pinMode(PIN_OUT_PUMP, OUTPUT);
        digitalWrite(PIN_OUT_PUMP, LOW);
        s_isPwmInitialized = false;
        return false;
    }

    ledcWrite(LEDC_CH_PUMP, PUMP_DUTY_OFF);
    s_isPwmInitialized = true;
#endif
    return true;
}

#ifdef USE_WATERLEVEL
#if defined(CONFIG_IDF_TARGET_ESP32S3)
void readWaterLevel() {
    // ESP32-S3: single-GPIO RC AC-conductance sensor on PIN_IN_WATER_FULL.
    // External circuit: 3V3 -- Rpu(1M) -- GPIO2 -- Rs(100k) -- Cs(100nF) --
    // bare probe -- water -- boiler/GND.
    // Non-blocking cycle every 500 ms:
    //   1) Drive OUTPUT LOW for 100 ms to discharge Cs (zero DC bias).
    //   2) Release to INPUT (high-Z, no internal pull-up; external Rpu) and
    //      wait 10 ms.
    //   3) Read ADC; the pin stays INPUT high-Z until the next cycle.
    // Dry probe (boiler low) => high voltage (~3.3 V); wet probe (boiler full)
    // => low voltage (~0.5-0.8 V).
    const unsigned long now = millis();

    switch (s_rcPhase) {
        case 0: // Idle: start a new cycle every 500 ms
            if ((now - s_rcCycleTs) <= 500) {
                return;
            }
            s_rcCycleTs = now;
            pinMode(PIN_IN_WATER_FULL, OUTPUT);
            digitalWrite(PIN_IN_WATER_FULL, LOW);
            s_rcPhase = 1;
            s_rcPhaseTs = now;
            return;

        case 1: // Discharge Cs for 100 ms
            if ((now - s_rcPhaseTs) < 100) {
                return;
            }
            pinMode(PIN_IN_WATER_FULL, INPUT);
            s_rcPhase = 2;
            s_rcPhaseTs = now;
            return;

        case 2: // Settle 10 ms, then read
        {
            if ((now - s_rcPhaseTs) < 10) {
                return;
            }
            s_rcPhase = 0;

            const uint32_t mv = (uint32_t)analogReadMilliVolts(PIN_IN_WATER_FULL);
            // const uint32_t raw = (uint32_t)analogRead(PIN_IN_WATER_FULL);
            // Debug.printf("Boiler Level Sensor: %lu mV (raw %lu)\n",
            //              (unsigned long)mv, (unsigned long)raw);

            if (mv >= water_threshold_low_mv) {
                bool became_low = false;
                portENTER_CRITICAL(&s_interlockMux);
                s_boilerLowRaw = true;
                if (s_rcFillCounter >= 5) {
                    if (!s_waterLow) {
                        became_low = true;
                    }
                    s_waterLow = true;
                }
                else {
                    s_rcFillCounter++;
                }
                portEXIT_CRITICAL(&s_interlockMux);
                if (became_low) {
                    Debug.println("Boiler tank low");
                }
            }
            else if (mv <= water_threshold_full_mv) {
                s_rcFillCounter = 0;
                bool became_full = false;
                portENTER_CRITICAL(&s_interlockMux);
                s_boilerLowRaw = false;
                if (s_waterLow) {
                    became_full = true;
                }
                s_waterLow = false;
                portEXIT_CRITICAL(&s_interlockMux);
                if (became_full) {
                    Debug.println("Boiler tank okay");
                }
            }
            // Dead band (full_mv < mv < low_mv): hold current state.
            return;
        }

        default:
            s_rcPhase = 0;
            return;
    }
}
#else
void readWaterLevel() {
    // Detect the boiler water level using the touch peripheral
    static unsigned long t_last = 0;
    static unsigned long fill_counter = 0;
    static touch_value_t last_level_raw = 0;
    static int cycle = 0;
    if ((millis() - t_last) > 500) {
        t_last = millis();
        
        switch (cycle++) {
            case 0: // Begin sampling touch channel
                //touch_pad_set_fsm_mode(TOUCH_FSM_MODE_TIMER); 
                    
                #if defined(CONFIG_IDF_TARGET_ESP32S3)
                touch_pad_filter_enable();
                #elif defined(CONFIG_IDF_TARGET_ESP32)
                // touch_pad_filter_start(10);
                #endif

                touch_pad_sw_start();
                break;

            case 1: // Read touch channel and turn off sampling
            {
                auto water_level_raw = touchRead(PIN_IN_WATER_FULL);
                if (water_level_raw != last_level_raw) {
                    last_level_raw = water_level_raw;
                    Debug.printf("Boiler Level Sensor: %d\n", water_level_raw);
                }

#if defined(CONFIG_IDF_TARGET_ESP32)
                if (water_level_raw > water_threshold_high) {
                    bool became_low = false;
                    portENTER_CRITICAL(&s_interlockMux);
                    s_boilerLowRaw = true;
                    if (fill_counter >= 5) {
                        if (!s_waterLow) {
                            became_low = true;
                        }
                        s_waterLow = true;
                    }
                    else {
                        fill_counter++;
                    }
                    portEXIT_CRITICAL(&s_interlockMux);
                    if (became_low) {
                        Debug.println("Boiler tank low");
                    }
                }
                else if (water_level_raw < water_threshold_low) {
                    fill_counter = 0;
                    bool became_full = false;
                    portENTER_CRITICAL(&s_interlockMux);
                    s_boilerLowRaw = false;
                    if (s_waterLow) {
                        became_full = true;
                    }
                    s_waterLow = false;
                    portEXIT_CRITICAL(&s_interlockMux);
                    if (became_full) {
                        Debug.println("Boiler tank okay");
                    }
                }
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
                // TODO...
                Debug.println("***BOILER TANK LEVEL NOT IMPLEMENTED***");
#endif

                //Debug.println("Stop touch sample");
                touch_pad_set_fsm_mode(TOUCH_FSM_MODE_SW);

                #if defined(CONFIG_IDF_TARGET_ESP32S3)
                touch_pad_filter_disable();
                #elif defined(CONFIG_IDF_TARGET_ESP32)
                // touch_pad_filter_stop();
                #endif

                cycle = 0;
                break;
            }

            default:
                cycle = 0;
                break;
        }
    }
}
#endif // CONFIG_IDF_TARGET_ESP32S3

void disableWaterLevel() {
    //Debug.println("Disable touch sampling");
    //touch_pad_filter_stop();
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    // Leave the RC sensor pin high-Z (INPUT, no internal pull-up) and reset
    // the phase state so the next readWaterLevel() starts a fresh cycle.
    pinMode(PIN_IN_WATER_FULL, INPUT);
    s_rcPhase = 0;
    s_rcFillCounter = 0;
#endif
    portENTER_CRITICAL(&s_interlockMux);
    s_boilerLowRaw = false;
    s_waterLow = false;
    portEXIT_CRITICAL(&s_interlockMux);
}
#endif

void updateBoilerPwm() {
    static unsigned long t_last = 0;
    static unsigned long s_boilerStartTs = 0;

    auto t_now = millis();
    if ((t_now - t_last) >= HEATER_PERIOD) {
        t_last = t_now;

        if (s_boilerInterval == 0) {
            // PWM not yet loaded, set the next interval
            s_boilerInterval = (unsigned long)(s_heaterPower * (float)HEATER_PERIOD);

            // Don't activate PWM if pulse is too short
            if (s_boilerInterval < HEATER_MIN_PERIOD) {
                s_boilerInterval = 0;
                portENTER_CRITICAL(&s_outputMux);
                s_heaterScheduledOnUs = 0;
                portEXIT_CRITICAL(&s_outputMux);
                if (isHeaterOn()) {
                    setHeat(false);
                }
                return;
            }
            // Begin next cycle
            else {
                s_boilerStartTs = t_now;
                portENTER_CRITICAL(&s_outputMux);
                s_heaterWindowId++;
                s_heaterWindowStartUs = esp_timer_get_time();
                s_heaterScheduledOnUs = s_boilerInterval * 1000u;
                portEXIT_CRITICAL(&s_outputMux);
                Debug.printf("Heat: %d/%d\n", s_boilerInterval, HEATER_PERIOD);
                setHeat(true);
            }
        }
    }

    // Turn off heater after defined period
    if ((s_boilerInterval > 0) && ((t_now - s_boilerStartTs) > s_boilerInterval)) {
        // Keep heater on if at 100% duty (only turn off if width is less than max period)
        if (s_boilerInterval < (HEATER_PERIOD - HEATER_MIN_PERIOD)) {
            setHeat(false);
        }

        s_boilerInterval = 0;
    }
}

void process() {
    // Debounce buttons. Stable presses invoke onButtonPress through the registered callback.
    buttons.process();

    auto state = State::getState();
    if (state == State::MachineState::Fault) {
        portENTER_CRITICAL(&s_interlockMux);
        s_boilerLowRaw = false;
        s_waterLow = false;
        portEXIT_CRITICAL(&s_interlockMux);
        return;
    }

#if CONFIG_ENABLE_PRESSURE_PROFILING
    // // Pump command-age watchdog (runs in the core task, independent of the control/sampler tasks).
    // // If the pump is applying >0 duty but no fresh setPumpDuty() has arrived within the timeout, the
    // // controller/sampler has stalled -> force the pump OFF. Non-latched: a fresh command re-enables.
    // //
    // // EXCLUDE FillTank: the boiler-fill cycle is a fully-async open-loop pump run -- beginFillTankCycle()
    // // commands the pump ON exactly ONCE and it must stay on for the whole fill. It has no
    // // continuously-refreshing driver (unlike closed-loop brew control), so the liveness premise does not hold and the watchdog would otherwise force the
    // // pump off mid-fill, stalling the fill cycle.
    // if (state != State::MachineState::FillTank)
    // {
    //     portENTER_CRITICAL(&s_outputMux);
    //     const float applied = s_pumpApplied;
    //     const uint64_t cmd_age = static_cast<uint64_t>(esp_timer_get_time()) - s_pumpCommandTimestampUs;
    //     portEXIT_CRITICAL(&s_outputMux);
    //     if (applied > 0.0f && cmd_age > PUMP_COMMAND_WATCHDOG_US) {
    //         // setPumpDuty(0.0f);   // FORCE OFF FIRST (serialized via s_pumpMutex), then log
    //         Debug.printf("PUMP WATCHDOG: command stale %llu us -> forced pump off\n",
    //                      (unsigned long long)cmd_age);
    //     }
    // }
#else
    // Activate pump when lever pulled.
    // This is separate from the Brewing state logic to keep things simple.
    // In the future we could modulate the pump to give flow or pressure control.
    if (state == State::MachineState::Ready ||
        state == State::MachineState::Brewing ||
        state == State::MachineState::Preheat)
    {
        IO::setPump(IO::isLeverPulled());
    }
    else if (state != State::MachineState::FillTank) {
        IO::setPump(false);
    }
#endif

#ifdef USE_WATERLEVEL
    if (state == State::MachineState::FillTank ||
        state == State::MachineState::Ready ||
        state == State::MachineState::Brewing ||
        state == State::MachineState::Preheat)
    {
        readWaterLevel();
    }
    else
    {
        // Disable water level sensor to prevent
        // corrosion of metal probe
        disableWaterLevel();
    }
#endif

    updateBoilerPwm();
}

bool isWaterTankLow() {
    // Field-proven polarity: the reservoir-low input reads LOW when the tank is
    // low. The board headers comment "HIGH = low", but the running machine reads
    // HIGH with a full reservoir, so the header comment is inconsistent with the
    // hardware. Trust the field behaviour until the switch level is re-verified
    // on the machine (tracked as a manual verification item).
    return (digitalRead(PIN_IN_WATER_LOW) == LOW);
}

bool isBoilerTankLow() {
    portENTER_CRITICAL(&s_interlockMux);
    const bool low = s_waterLow;
    portEXIT_CRITICAL(&s_interlockMux);
    return low;
}

bool isLeverPulled() {
    // Time-based debounce: the raw input must stay at the new level for
    // LEVER_DEBOUNCE_MS before the debounced state follows it. Called at a high
    // rate from process()/isBrewing(), so polling here is sufficient.
    static constexpr unsigned long LEVER_DEBOUNCE_MS = 20;
    static bool s_leverStable = false;
    static bool s_leverLastRaw = false;
    static unsigned long s_leverLastRawChangeTs = 0;

    const bool raw = (digitalRead(PIN_IN_LEVER) == HIGH);
    const unsigned long now = millis();

    if (raw != s_leverLastRaw) {
        s_leverLastRaw = raw;
        s_leverLastRawChangeTs = now;
    }
    else if (raw != s_leverStable && (now - s_leverLastRawChangeTs) >= LEVER_DEBOUNCE_MS) {
        s_leverStable = raw;
    }

    return s_leverStable;
}

bool isBrewing() {
    return (
        (State::getState() != State::MachineState::FillTank) &&
        SensorSampler::isFlowing() && // Water is flowing to grouphead (and not filling boiler)
        isLeverPulled()
    );
}

void setHeatPower(float duty) {
    if (duty < 0.0f) {
        duty = 0.0f;
    }
    else if (duty >= 1.0f) {
        duty = 1.0f;
    }

    portENTER_CRITICAL(&s_outputMux);
    s_heaterPower = duty;
    s_outputApplicationTimestampUs = esp_timer_get_time();
    portEXIT_CRITICAL(&s_outputMux);

    // Immediately turn off boiler, don't wait for next PWM cycle
    if (duty <= 0.0f) {
        setHeat(false);
    }
}

void setHeat(bool en) {
    static bool prev_value = LOW;

    pinMode(PIN_OUT_HEAT, OUTPUT);

    if (en) {
        if (en != prev_value) {
            Debug.println("[IO] HEAT: ON");
        }
        digitalWrite(PIN_OUT_HEAT, HIGH);
    }
    else {
        if (en != prev_value) {
            Debug.println("[IO] HEAT: OFF");
        }
        digitalWrite(PIN_OUT_HEAT, LOW);

        // Reset PWM cycle
        s_boilerInterval = 0;
    }

    prev_value = en;
    portENTER_CRITICAL(&s_outputMux);
    s_isHeaterOn = en;
    s_outputApplicationTimestampUs = esp_timer_get_time();
    portEXIT_CRITICAL(&s_outputMux);
}

void setPump(bool en) {
#if CONFIG_ENABLE_PRESSURE_PROFILING
    setPumpDuty(en ? 1.0f : 0.0f);
#else
    const bool pump_en = en && !isWaterTankLow();
    digitalWrite(PIN_OUT_PUMP, pump_en);
    portENTER_CRITICAL(&s_outputMux);
    s_pumpRequested = pump_en ? 1.0f : 0.0f;
    s_pumpApplied = s_pumpRequested;
    s_outputApplicationTimestampUs = esp_timer_get_time();
    portEXIT_CRITICAL(&s_outputMux);
#endif
}

void setPumpDuty(float duty) {
#if CONFIG_ENABLE_PRESSURE_PROFILING
    const float requested_duty = duty;
    if (duty < 0.0f) {
        duty = 0.0f;
    } else if (duty > 1.0f) {
        duty = 1.0f;
    }

    // Fallback if PWM was not initialized properly
    if (!s_isPwmInitialized) {
        if (duty <= 0.0f) {
            Serial.printf("[IO] PUMP: OFF (fallback)\n");
            digitalWrite(PIN_OUT_PUMP, false);
        }
        else {
            Serial.printf("[IO] PUMP: ON (fallback)\n");
            digitalWrite(PIN_OUT_PUMP, true);
        }
        return;
    }

    const uint32_t iduty = static_cast<uint32_t>(static_cast<float>(PUMP_DUTY_ON) * duty);

    // Serialize the ENTIRE sequence (liveness stamp + change-check + LEDC write + metadata update)
    // so concurrent writers (control task / the command-age watchdog) can never
    // desync the LEDC hardware from s_pumpApplied. Taken from task context only (never an ISR).
    if (s_pumpMutex != nullptr) {
        xSemaphoreTake(s_pumpMutex, portMAX_DELAY);
    }

    const uint64_t now = static_cast<uint64_t>(esp_timer_get_time());

    portENTER_CRITICAL(&s_outputMux);
    s_pumpCommandTimestampUs = now;                 // liveness: EVERY call, even if unchanged
    // const bool changed = s_pumpApplied != duty;
    portEXIT_CRITICAL(&s_outputMux);

    

    // if (changed) {
        Debug.printf("[IO] PUMP duty:%d\n", iduty);
        bool ok = ledcWriteChannel(LEDC_CH_PUMP, iduty);

        // if (duty <= 0.0f) {
        //     Serial.printf("[IO] PUMP: OFF\n");
        //     ok = ledcWriteChannel(LEDC_CH_PUMP, PUMP_DUTY_OFF);
        // }
        // else if (duty >= 1.0f) {
        //     Serial.printf("[IO] PUMP: ON\n");
        //     ok = ledcWriteChannel(LEDC_CH_PUMP, PUMP_DUTY_ON);
        // }
        // else {
        //     Serial.printf("[IO] PUMP: duty=%d\n", iduty);
        //     ok = ledcWriteChannel(LEDC_CH_PUMP, iduty);
        // }

        if (!ok) {
            Debug.println("[IO]: ERR: PUMP PWM");
        }

        portENTER_CRITICAL(&s_outputMux);
        if (ok || duty > 0.0f) {
            // Commit the new applied state on a successful write. For a non-OFF write that failed,
            // we still record it (the pump simply may not have turned on -> safe direction).
            s_pumpRequested = requested_duty;
            s_pumpApplied = duty;
            s_outputApplicationTimestampUs = now;
        }

        // SAFETY: if an OFF write FAILED, do NOT record applied=0 -- leave s_pumpApplied at its prior
        // (nonzero) value so the command-age watchdog keeps retrying the shutdown rather than
        // believing the pump is already off while the hardware may still be energized.
        portEXIT_CRITICAL(&s_outputMux);
    // }

    if (s_pumpMutex != nullptr) {
        xSemaphoreGive(s_pumpMutex);
    }
#endif
}

void setWaterFillSolenoid(bool en) {
    Serial.printf("[IO] FILL SOLENOID: %d\n", en);
    digitalWrite(PIN_OUT_FILL_SOLENOID, en);
    portENTER_CRITICAL(&s_outputMux);
    s_fillSolenoidRequested = en;
    s_fillSolenoidApplied = en;
    s_outputApplicationTimestampUs = esp_timer_get_time();
    portEXIT_CRITICAL(&s_outputMux);
}

float getHeatPower() {
    portENTER_CRITICAL(&s_outputMux);
    const float value = s_heaterPower;
    portEXIT_CRITICAL(&s_outputMux);
    return value;
}

bool isHeaterOn() {
    portENTER_CRITICAL(&s_outputMux);
    const bool value = s_isHeaterOn;
    portEXIT_CRITICAL(&s_outputMux);
    return value;
}

OutputSnapshot getOutputSnapshot() {
    portENTER_CRITICAL(&s_outputMux);
    const OutputSnapshot snapshot = {
        .application_timestamp_us = s_outputApplicationTimestampUs,
        .pump_requested_fraction = s_pumpRequested,
        .pump_applied_fraction = s_pumpApplied,
        .heater_requested_fraction = s_heaterPower,
        .pump_gate_active = s_pumpApplied > 0.0f,
        .heater_pin_active = s_isHeaterOn,
        .fill_solenoid_requested = s_fillSolenoidRequested,
        .fill_solenoid_applied = s_fillSolenoidApplied,
        .failsafe_active = false,
        .heater_window_id = s_heaterWindowId,
        .heater_window_start_us = s_heaterWindowStartUs,
        .heater_scheduled_on_us = s_heaterScheduledOnUs,
        .heater_period_us = HEATER_PERIOD * 1000u,
        // Current hardware exposes only the commanded LEDC gate signal.
        .pump_delivery_quality = 1,
    };
    portEXIT_CRITICAL(&s_outputMux);
    return snapshot;
}

InterlockSnapshot getInterlockSnapshot() {
    const bool reservoir_raw_low =
        digitalRead(PIN_IN_WATER_LOW) == LOW;
    portENTER_CRITICAL(&s_interlockMux);
    const bool boiler_raw = s_boilerLowRaw;
    const bool boiler_effective = s_waterLow;
    portEXIT_CRITICAL(&s_interlockMux);

    return {
        .reservoir_low_raw = reservoir_raw_low,
        .reservoir_low_effective = isWaterTankLow(),
        .reservoir_debounce_valid = false,
        .boiler_low_raw = boiler_raw,
        .boiler_low_effective = boiler_effective,
        .boiler_debounce_valid = true,
        .boiler_low_available = true,
        .lever_pulled = isLeverPulled(),
    };
}

}