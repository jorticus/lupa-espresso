#include <Arduino.h>
#include "StateMachine.h"
#include "Display.h"
#include "IO.h"
#include "UI.h"
#include "Debug.h"
#include "SensorSampler.h"
#include "config.h"
#include "HeatControl.h"
#include "BrewControl.h"
#include "HomeAssistant.h"
#if CONFIG_ENABLE_CONTROL_API
#include "Capture.h"
#endif

namespace State {

static MachineState uiState        = MachineState::Init;
static FaultState uiFault          = FaultState::NoFault;
static const char* uiFaultMessage  = nullptr;
static BrewStats brewStats         = {0};
static portMUX_TYPE s_snapshotMux = portMUX_INITIALIZER_UNLOCKED;

static void setUiStateLocked(MachineState state) {
    portENTER_CRITICAL(&s_snapshotMux);
    uiState = state;
    portEXIT_CRITICAL(&s_snapshotMux);
}

static void setUiFaultLocked(FaultState fault, const char* message) {
    portENTER_CRITICAL(&s_snapshotMux);
    uiFault = fault;
    uiFaultMessage = message;
    portEXIT_CRITICAL(&s_snapshotMux);
}

const unsigned long lever_debounce_interval_ms = 500;
static unsigned long t_idle_start = 0;
static unsigned long t_error_start = 0;
static unsigned long t_steam_start = 0;
static bool power_state = true;

static const char* const UiState_Str[] = {
    "Off",
    "Init",
    "Pre-Heat",
    "Ready",
    "Fault",
    "Brewing",
    "PostBrew",
    "Firmware Update",
    "Sleep",
    "Tuning",
    "Fill Tank",
    "Stabilize",
    "Sensor Test",
    "UI Test"
};

static const char* const FaultState_Str[] = {
    "No Fault",
    "Low Water",
    "Over Temperature",
    "Sensor Failure",
    "Failsafe Recovery",
    "Software Panic",
    "Not Heating",
    "Firmware Update Failure"
};

static_assert(
    sizeof(UiState_Str) / sizeof(UiState_Str[0]) ==
        static_cast<size_t>(MachineState::UiTest) + 1,
    "UiState_Str must match MachineState");
static_assert(
    sizeof(FaultState_Str) / sizeof(FaultState_Str[0]) ==
        static_cast<size_t>(FaultState::FirmwareUpdateFailure) + 1,
    "FaultState_Str must match FaultState");

void setState(MachineState state) {
    setUiStateLocked(state);
}

MachineState getState() {
    portENTER_CRITICAL(&s_snapshotMux);
    const MachineState state = uiState;
    portEXIT_CRITICAL(&s_snapshotMux);
    return state;
}

Snapshot getSnapshot() {
    portENTER_CRITICAL(&s_snapshotMux);
    const Snapshot snapshot = {
        uiState,
        uiFault,
        uiFaultMessage,
        brewStats,
    };
    portEXIT_CRITICAL(&s_snapshotMux);
    return snapshot;
}

const char* toString(MachineState state) {
    const size_t index = static_cast<size_t>(state);
    if (index < sizeof(UiState_Str) / sizeof(UiState_Str[0])) {
        return UiState_Str[index];
    }
    return "Unknown";
}

const char* toString(FaultState state) {
    const size_t index = static_cast<size_t>(state);
    if (index < sizeof(FaultState_Str) / sizeof(FaultState_Str[0])) {
        return FaultState_Str[index];
    }
    return "Unknown";
}

void setFault(FaultState state, const char* msg) {
    if (msg != nullptr) {
        Debug.printf("FAULT: %d (%s)\n", state, msg);
    } else {
        Debug.printf("FAULT: %d\n", state);
    }

    setUiFaultLocked(state, msg);
    setUiStateLocked(MachineState::Fault);
}


static void printState(MachineState uiState) {
    Debug.print(toString(uiState));
}

void resetIdleTimer() {
    Debug.println("Reset idle timer\n");
    t_idle_start = millis();
}

void setPowerControl(bool pwr)
{
    Debug.print("POWER: ");
    Debug.println(pwr ? "ON" : "OFF");

    if (pwr) {
        const MachineState current = getState();
        if (current == MachineState::Off || current == MachineState::Sleep) {
            setUiStateLocked(MachineState::Preheat);
            resetIdleTimer();
        }
    }
    else {
        setUiStateLocked(MachineState::Off);
    }

    // Force an update of state before returning to ensure
    // we're in the right state before updating the UI,
    // as machine may be faulted, or already preheated, etc.
    processState();
}

/// @brief Detect faults during active states and enter a faulted state if needed
bool detectFaults()
{
    if (IO::isWaterTankLow()) {
        uiFault = FaultState::LowWater;
        uiState = MachineState::Fault;
        return true;
    }
    return false;
}

/// @brief Determine if temperature is within the allowable PID tuning range
/// @param t Current RTD1/HX temperature
/// @return true if temperature is in range of PID tune
bool isTemperatureInTuningRange(float t) {
    // PID tuning mode, wait until we get close to the PID control range
    return (t >= (CONFIG_HX_TUNING_TEMPERATURE_C - CONFIG_HX_PID_RANGE_C));
}

/// @brief Begin a brew
void beginBrew()
{
    resetIdleTimer();
    auto t_now = millis();

    // TODO: This broke after moving into a task
    // // De-bounce
    // // (prevent another shot from being registered if lever is quickly released and pulled again)
    // if ((brewStats.end_brew_time > 0) && ((t_now - brewStats.end_brew_time) < lever_debounce_interval_ms)) {
    //     return;
    // }

    // Restart brew timer
    portENTER_CRITICAL(&s_snapshotMux);
    brewStats.start_brew_time = t_now;
    brewStats.end_brew_time = 0;
    brewStats.preinfuse_volume = 0;
    brewStats.total_volume = 0;
    brewStats.avg_brew_pressure = 0.0f;
    brewStats.brew_pressure_avg_count = 0;
    portEXIT_CRITICAL(&s_snapshotMux);

    // Reset flow accumulation
    SensorSampler::resetFlowCounter();

    BrewControl::start();
}

/// @brief End a brew
void endBrew()
{
    BrewControl::stop();

    resetIdleTimer();

    UI::uiFreezeGraphs();

    // Stop brew timer
    portENTER_CRITICAL(&s_snapshotMux);
    brewStats.end_brew_time = millis();
    const unsigned long brew_duration =
        brewStats.end_brew_time - brewStats.start_brew_time;
    brewStats.total_volume = SensorSampler::getNetGroupVolume();
    const BrewStats debug_stats = brewStats;
    portEXIT_CRITICAL(&s_snapshotMux);

    auto metrics = BrewControl::getMetrics();

    Debug.println("-- BREW STATISTICS --");
    Debug.printf("  Time:           %d ms\n", brew_duration);
    Debug.printf("  Deviation:      %.1f\n", metrics.deviation);
    Debug.printf("  Effort:         %.2f\n", metrics.effort);
    Debug.printf("  MeanP:          %.1f Bar\n", debug_stats.avg_brew_pressure);
    Debug.printf("  Vol(preinfuse): %.1f mL\n", debug_stats.preinfuse_volume);
    Debug.printf("  Vol(total):     %.1f mL\n", debug_stats.total_volume);
    Debug.println();

#if true
    // Switch into steaming mode (only if brew was longer than 10sec)
    if (brew_duration > 10000) {
        HeatControl::setProfile(HeatControl::BoilerProfile::Steam);
    }
#endif
}

/// @brief Process brewing state
void stateBrew()
{
    float pressure = SensorSampler::getPressure();

    // Detect end of pre-infusion by looking at when the pressure goes above a threshold
    const float brew_pressure_threshold = 7.5f;
    portENTER_CRITICAL(&s_snapshotMux);
    if ((brewStats.preinfuse_volume < 0.01f) && (pressure > brew_pressure_threshold)) {
        brewStats.preinfuse_volume = SensorSampler::getNetGroupVolume();
        brewStats.avg_brew_pressure = 0.0f;
        brewStats.brew_pressure_avg_count = 0;
    }
    portEXIT_CRITICAL(&s_snapshotMux);

    // Detect not getting up to pressure
    // Usually preinfusion lasts 6-7 seconds, but this is mechanically controlled.
    const unsigned long max_preinfuse_time_ms = 8000;
    portENTER_CRITICAL(&s_snapshotMux);
    const unsigned long start_brew_time = brewStats.start_brew_time;
    portEXIT_CRITICAL(&s_snapshotMux);
    if ((millis() - start_brew_time) > max_preinfuse_time_ms) {
        if (pressure < brew_pressure_threshold) {
            //State::setFault(FaultState::NotHeating);
            // TODO: How to indicate this to the user?
        }
    }

    // Accumulate statistics
    portENTER_CRITICAL(&s_snapshotMux);
    brewStats.avg_brew_pressure += pressure;
    brewStats.brew_pressure_avg_count++;
    portEXIT_CRITICAL(&s_snapshotMux);
}

/// @brief Exit the post-brew phase
void resetPostBrew() {
    // Reset ready page after some timeout
    portENTER_CRITICAL(&s_snapshotMux);
    brewStats.end_brew_time = 0;
    brewStats.start_brew_time = 0;
    portEXIT_CRITICAL(&s_snapshotMux);

    resetIdleTimer();
}

bool isIdleTimeoutElapsed() {
    return ((t_idle_start > 0) && (CONFIG_IDLE_TIMEOUT_MS > 0) &&
        ((millis() - t_idle_start) >= (unsigned long)CONFIG_IDLE_TIMEOUT_MS));
}

bool isPostBrewTimeoutElapsed() {
    portENTER_CRITICAL(&s_snapshotMux);
    const bool elapsed =
        (brewStats.end_brew_time > 0) &&
        ((millis() - brewStats.end_brew_time) >=
         (unsigned long)CONFIG_BREW_FINISH_TIMEOUT_MS);
    portEXIT_CRITICAL(&s_snapshotMux);
    return elapsed;
}

void beginFillTankCycle()
{
    Debug.println("Boiler tank is low, activating fill cycle\n");
    IO::setWaterFillSolenoid(true);
    IO::setPump(true);
}

void stopFillTankCycle()
{
    IO::setPump(false);
    IO::setWaterFillSolenoid(false);
}

/// @brief One time trigger on state transition
/// @param lastState The previous state
/// @param newState The new state
void onStateChanged(MachineState lastState, MachineState newState) {

    // Detect and handle sleep state
    switch (newState) {
        case MachineState::Sleep:
            Display::setBrightness(CONFIG_IDLE_BRIGHTNESS);
            HeatControl::setProfile(HeatControl::BoilerProfile::Idle);
            break;
            
        case MachineState::Off:
            // Display::setBrightness(0.0f);
            // Display::turnOff();
            HeatControl::setProfile(HeatControl::BoilerProfile::Off);
            IO::failsafe();

            // When transitioning to the off state, start the power-off animation.
            // Display will be turned off when the animation completes.
            if (lastState != MachineState::Init) {
                UI::triggerAnimation(UI::Anim::PowerOff);
            }
            break;

        case MachineState::FirmwareUpdate:
            HeatControl::setProfile(HeatControl::BoilerProfile::Off);
            IO::failsafe();
            SensorSampler::stop();
            break;

        case MachineState::Fault:
            IO::failsafe();
            break;

        case MachineState::Brewing:
            beginBrew();
            break;
        case MachineState::PostBrew:
            break;

        case MachineState::FillTank:
            beginFillTankCycle();
            break;

        case MachineState::Tuning:
            HeatControl::setProfile(HeatControl::BoilerProfile::Tuning);
            // Fall through to default...
        default:
            if (lastState == MachineState::Off || lastState == MachineState::Sleep) {
                // When transitioning from Off->On, start the power-on animation.
                // This will set the display brightness as needed.
                UI::triggerAnimation(UI::Anim::PowerOn);
                //Display::setBrightness(CONFIG_FULL_BRIGHTNESS);
            }
            // else {
            //     Display::setBrightness(CONFIG_FULL_BRIGHTNESS);
            // }

            // Set boiler to the brew profile if waking up from an idle/off state
            // (ie, not in the Steam profile)
            auto profile = HeatControl::getProfile();
            if (profile == HeatControl::BoilerProfile::Idle ||
                profile == HeatControl::BoilerProfile::Off)
            {
                HeatControl::setProfile(HeatControl::BoilerProfile::Brew);
            }
            break;
    }
}

/// @brief Main state machine processing block
void processState()
{
    static MachineState _lastUiState = MachineState::Init;
    const MachineState current_state = getState();
    if (current_state != _lastUiState) {
#if CONFIG_ENABLE_CONTROL_API
        Capture::noteStateChange();
#endif
        printState(_lastUiState); Debug.print("->"); printState(current_state); Debug.println();
        onStateChanged(_lastUiState, current_state);
        _lastUiState = current_state;
    }

    // The state machine is structured by processing each state,
    // determining if a state change needs to happen,
    // and optionally performing an action on the transition to the new state.
    switch (current_state) {
        case MachineState::Init:
        case MachineState::Off:
            // Machine is off. State change to on is handled in IO.cpp via button event
            break;

        case MachineState::FirmwareUpdate:
            // Nothing to do in firmware update mode
            break;

        // NOTE: Sleep state is currently unused.
        // This is supposed to put the device into a lower power state that keeps the boiler warm but ready to heat back up to full temperature.
        // Measurements showed this doesn't save much power.
        case MachineState::Sleep:
            if (IO::isLeverPulled()) {
                // When waking from sleep, go to preheat state if we're not yet up to temperature
                if (SensorSampler::isHxTemperatureValid() && (!SensorSampler::isTemperatureStabilized())) {
                    setUiStateLocked(MachineState::Preheat);
                    resetIdleTimer();
                }
                else {
                    setUiStateLocked(MachineState::Brewing);
                }
            }
            break;


        case MachineState::Preheat:
        {
            if (detectFaults()) break;

            if (SensorSampler::isHxTemperatureValid()) {
                auto t = SensorSampler::getHxTemperature();
                if (CONFIG_DO_PID_TUNE && isTemperatureInTuningRange(t)) {
                    Debug.println("Begin PID tuning...");
                    setUiStateLocked(MachineState::Tuning);
                    break;
                }
                // Up to sleeping temperature, go to sleep
                else if (CONFIG_IDLE_AFTER_PREHEAT && (t > CONFIG_HX_IDLE_TEMPERATURE_C)) {
                    setUiStateLocked(MachineState::Sleep);
                    break;
                }
                // Close to the RTD1/HX brew target, go to ready.
                else if (SensorSampler::isTemperatureStabilized()) {
                    Debug.println("Temperature stabilized");
                    setUiStateLocked(MachineState::Ready);
                    resetIdleTimer();
                    break;
                }
                // TODO: Timeout fault if temperature never stabilizes...
            }

            if (IO::isBoilerTankLow()) {
                setUiStateLocked(MachineState::FillTank);
                break;
            }
            if (IO::isLeverPulled()) {
                // (Won't result in a good brew, but allow this for testing / flushing the system)
                // TODO: How should this behave with dynamic brew profiles? should we force a manual profile?
                setUiStateLocked(MachineState::Brewing);
                break;
            }

            bool pressureLow = SensorSampler::isPressureValid() && (SensorSampler::getPressure() < CONFIG_MIN_PRESSURE);
            if (pressureLow) {
                setUiStateLocked(MachineState::StabilizePressure);
                break;
            }
            break;
        }

        case MachineState::Ready:
        {
            if (detectFaults()) break;

            if (isIdleTimeoutElapsed()) {
                // TODO: This might not be working
                setPowerControl(false); // Turn machine off after timeout
                break;
            }

            // After post-brew timeout, return from steam to regular brew profile
            if (isPostBrewTimeoutElapsed()) {
                resetPostBrew();
                HeatControl::setProfile(HeatControl::BoilerProfile::Brew);
            }

            if (IO::isBoilerTankLow()) {
                setUiStateLocked(MachineState::FillTank);
                break;
            }
            if (IO::isLeverPulled()) {
                setUiStateLocked(MachineState::Brewing);
                break;
            }

            bool pressureLow = SensorSampler::isPressureValid() && (SensorSampler::getPressure() < CONFIG_MIN_PRESSURE);
            if (pressureLow) {
                setUiStateLocked(MachineState::StabilizePressure);
                break;
            }
            break;
        }


        case MachineState::Brewing:
        {
            // NOTE: Deliberately not checking boiler tank or faults
            // so we can finish the shot even if the water tank runs low.

            stateBrew();

            // If brew profile indicates end of shot, stop brewing
            if (BrewControl::isProfileComplete()) {
                endBrew();
                setUiStateLocked(MachineState::PostBrew);
            }
            // If lever is released, stop brewing even if profile not finished.
            else if (!IO::isLeverPulled()) {
                endBrew();
                setUiStateLocked(MachineState::Ready);
            }
            break;
        }

        case MachineState::PostBrew:
        {
            // Hold here until lever released
            if (!IO::isLeverPulled()) {
                setUiStateLocked(MachineState::Ready);
            }
            break;
        }

        case MachineState::StabilizePressure:
        {
            if (detectFaults()) {
                IO::setPump(false);
                break;
            }

            bool pressureLow = SensorSampler::isPressureValid() && (SensorSampler::getPressure() < (CONFIG_MIN_PRESSURE + 0.5f));
            if (!pressureLow) {
                IO::setPump(false);
                setUiStateLocked(MachineState::Preheat);
            }
            else {
                IO::setPump(true);
            }
            break;
        }

        case MachineState::Fault:
        {
            // If fault was low tank, and tank is no longer low, clear the fault.
            // Go directly to the preheat phase in case we're not up to temp,
            // since preheat will transition to ready if we are able to.
            // Transition Fault -> Preheat (-> Ready)
            portENTER_CRITICAL(&s_snapshotMux);
            const FaultState current_fault = uiFault;
            portEXIT_CRITICAL(&s_snapshotMux);
            if (current_fault == FaultState::LowWater && !IO::isWaterTankLow()) {
                setUiFaultLocked(FaultState::NoFault, nullptr);
                setUiStateLocked(MachineState::Preheat);
                resetIdleTimer();
            }

            if (t_error_start == 0) {
                t_error_start = millis();
            }
            else if ((millis() - t_error_start) > (unsigned long)CONFIG_FAULT_CLEAR_TIMEOUT_MS) {
                // Clear fault
                t_error_start = 0;
                setUiFaultLocked(FaultState::NoFault, nullptr);
                setUiStateLocked(MachineState::Preheat);
                resetIdleTimer();
            }
            break;
        }

        case MachineState::SensorTest:
        case MachineState::UiTest:
            if (detectFaults()) break;
            break;


        case MachineState::FillTank:
            // This state is entered when we need to fill the boiler tank.
            // Brewing is not allowed during this time.
            if (detectFaults()) {
                stopFillTankCycle();
                break;
            }

            if (!IO::isBoilerTankLow()) {
                Debug.println("Boiler Full");

                // Boiler tank is now full.
                // Go to preheat in case we are still preheating,
                // otherwise preheat will transition directly to Ready.
                uiState = MachineState::Preheat;

                IO::setPump(false);
                IO::setWaterFillSolenoid(false);
            }

            break;
    }
}


}