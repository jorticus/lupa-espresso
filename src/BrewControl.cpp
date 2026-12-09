#include <Arduino.h>
#include "SensorSampler.h"
#include "BrewControl.h"
#include "BrewProfiles.h"
#include "MqttParamManager.h"
#include "IO.h"
#include "HeatControl.h"
#include "Debug.h"
#include "Task.h"
#include "hardware.h"
#include "config.h"
#include "CascadeController.h"
#if CONFIG_ENABLE_CONTROL_API
#include "Capture.h"
#endif
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>

namespace BrewControl {

enum class ControlMode {
    Disabled,
    Pressure,
    FlowRate
};

struct ControlPolicy {
    uint32_t max_invalid_pressure_ticks = 5;  // ~0.5 s at the 100 ms sample rate
    float flow_pressure_ceiling_bar = 9.5f;
    float cascade_hardcut_bar = 11.5f;
    float channel_flow_factor = 1.8f;
    float channel_flow_offset_ml_s = 1.5f;
    float fill_duty = 1.0f;
    float profile_handoff_bar = 0.5f;
    uint32_t profile_max_fill_ms = 6000;
    float standard_handoff_bar = 4.0f;
    uint32_t standard_max_fill_ms = 8000;
    float fill_reported_command_bar = 3.0f;
    float dynamic_pressure_step_bar = 1.5f;
    float dynamic_pressure_gap_bar = 2.0f;
    float enabled_pressure_floor_bar = 0.05f;
    uint32_t minimum_summary_ticks = 10;
    uint32_t channel_threshold_percent = 15;
    uint32_t saturation_threshold_percent = 40;
};

static constexpr ControlPolicy CONTROL_POLICY = {};

struct ShotAccumulator {
    double pressure_bar = 0.0;
    double conductance = 0.0;
    double duty = 0.0;
    uint32_t regulated_ticks = 0;
    uint32_t channel_ticks = 0;
    uint32_t saturated_ticks = 0;
};

struct RuntimeState {
    // Task lifecycle: these fields schedule work and allow the state machine
    // to stop a running shot, including an externally triggered profile end.
    TaskHandle_t task = nullptr;
    bool run = false;
    bool trigger_brew_end = false;
    uint32_t start_time_ms = 0;
    uint32_t invalid_pressure_ticks = 0;

    // Profile selection and configured targets persist while no shot is active.
    BrewProfile profile = BrewProfile::Standard;
    ControlMode control_mode = ControlMode::Pressure;
    float setpoint_pressure = CONFIG_TARGET_BREW_PRESSURE;
    float setpoint_flow_rate = 0.0f;

    // Dynamic profile sequencing is independent from controller internals.
    std::string dynamic_profile_name;
    ProfileDefs::Profile dynamic_profile;
    int profile_stage_index = 0;
    int profile_stage_last_index = -1;

    // Active controller and shot lifecycle. The cascade owns estimator state;
    // BrewControl owns phase transitions and per-shot correlation metadata.
    CascadeController cascade;
    ShotPhase shot_phase = ShotPhase::Inactive;
    uint32_t regulate_start_ms = 0;
    float previous_profile_setpoint = 0.0f;
#if CONFIG_ENABLE_CONTROL_API
    uint32_t shot_id = 0;
    Capture::ShotAbortReason abort_reason =
        Capture::ShotAbortReason::LeverRelease;
#endif
    float peak_pressure_bar = 0.0f;

    // Real-time publication is protected independently from summary publication.
    // Legacy BrewMetrics are derived from this observation instead of stored twice.
    ControlObservation observation = {};
    portMUX_TYPE observation_mux = portMUX_INITIALIZER_UNLOCKED;
    uint64_t last_timestamp_us = 0;
    bool metrics_valid = false;

    // Completed-shot summary input. These counters cover regulated ticks only.
    ShotAccumulator shot_accumulator;
    ShotSummary last_summary = {};
    portMUX_TYPE summary_mux = portMUX_INITIALIZER_UNLOCKED;
};

static RuntimeState s_runtime;

MqttParam::Parameter<float> param_brewPressure("brew/pressure", CONFIG_TARGET_BREW_PRESSURE, [] (float val) { 
    s_runtime.setpoint_pressure = val;
    if (s_runtime.profile == BrewProfile::FixedPressure) setPressure(val);
});
MqttParam::Parameter<float> param_brewFlowRate("brew/flow",     1.0f, [] (float val) {
    s_runtime.setpoint_flow_rate = val;
    if (s_runtime.profile == BrewProfile::FixedFlow) setFlowRate(val);
});

static void setControlMode(ControlMode mode) {
    if (s_runtime.control_mode != mode) {
        s_runtime.control_mode = mode;

        switch (mode) {
            case ControlMode::Disabled:
                Debug.println("PID Regulation: Disabled");
                break;

            case ControlMode::Pressure:
                Debug.println("PID Regulation: Pressure");
                break;

            case ControlMode::FlowRate:
                Debug.println("PID Regulation: Flow Rate");
                break;
        }

        IO::setPump(false);
    }
}


void disableOutput() {
    IO::setPump(false);
    setControlMode(ControlMode::Disabled);
}

void endBrew() {
    disableOutput();
    s_runtime.trigger_brew_end = true;
}

void setPressure(float sp) {
    Debug.printf("Target pressure: %.1f\n", sp);

    if (sp <= __FLT_EPSILON__) {
        disableOutput();
        return;
    }

    setControlMode(ControlMode::Pressure);
    s_runtime.setpoint_pressure = sp;
}

void setFlowRate(float sp) {
    Debug.printf("Target flowrate: %.1f\n", sp);

    if (sp <= __FLT_EPSILON__) {
        disableOutput();
        return;
    }

    setControlMode(ControlMode::FlowRate);
    s_runtime.setpoint_flow_rate = sp;
}


void processDynamic(const ProfileDefs::State& state)
{
    const size_t numStages = s_runtime.dynamic_profile.size();
    if (s_runtime.profile_stage_index >= numStages) {
        return; // No more steps
    }

    // Loop until no more stages can be advanced
    bool advance = false;
    do {
        auto& stage = s_runtime.dynamic_profile[s_runtime.profile_stage_index];

        if (s_runtime.profile_stage_last_index != s_runtime.profile_stage_index) {
            s_runtime.profile_stage_last_index = s_runtime.profile_stage_index;
            Debug.printf(
                "Profile step %d/%d: ",
                s_runtime.profile_stage_index + 1,
                s_runtime.dynamic_profile.size());
            std::visit([](auto& st) { st.print(); }, stage);
            std::visit([](auto& st) { st.activate(); }, stage);
        }

        // Call per PID iteration (~100ms)
        advance = std::visit([&](auto& st) { return st.step(state); }, stage);
        if (advance) {
            s_runtime.profile_stage_index++;
        }
    }
    while (advance && (s_runtime.profile_stage_index < numStages));
}


void notifyTick() {
    xTaskNotifyGive(s_runtime.task);
}

struct RegulationResult {
    float duty;
    float command;
    ControlMode mode;
};

struct ControlTickInput {
    uint64_t start_us;
    uint32_t now_ms;
    uint32_t shot_time_ms;
    uint32_t dt_us;
    uint32_t overrun_total;
    float pressure_bar;
    float flow1_ml_s;
    float flow2_ml_s;
    float dt_s;
};

struct FillPolicy {
    float handoff_pressure_bar;
    uint32_t maximum_duration_ms;
    bool disarm_preinfusion_cap;
};

static FillPolicy fillPolicy(BrewProfile profile) {
    switch (profile) {
        case BrewProfile::Standard:
            // The standard shot purges more air before regulated pressure takes over.
            return {
                CONTROL_POLICY.standard_handoff_bar,
                CONTROL_POLICY.standard_max_fill_ms,
                true,
            };
        case BrewProfile::FixedPressure:
        case BrewProfile::FixedFlow:
        case BrewProfile::Dynamic:
            // Named/fixed profiles hand off immediately after pressure is established.
            return {
                CONTROL_POLICY.profile_handoff_bar,
                CONTROL_POLICY.profile_max_fill_ms,
                false,
            };
    }
    return {
        CONTROL_POLICY.profile_handoff_bar,
        CONTROL_POLICY.profile_max_fill_ms,
        false,
    };
}

static RegulationResult runCascade(
    ControlMode mode,
    float command,
    const ControlTickInput& input) {
    switch (mode) {
        case ControlMode::Pressure:
            return {
                s_runtime.cascade.tick(
                    command,
                    input.pressure_bar,
                    input.flow1_ml_s,
                    input.dt_s),
                command,
                ControlMode::Pressure,
            };
        case ControlMode::FlowRate:
            return {
                s_runtime.cascade.tickFlow(
                    command,
                    input.pressure_bar,
                    input.flow1_ml_s,
                    CONTROL_POLICY.flow_pressure_ceiling_bar,
                    input.dt_s),
                command,
                ControlMode::FlowRate,
            };
        case ControlMode::Disabled:
            return {0.0f, 0.0f, ControlMode::Disabled};
    }
    return {0.0f, 0.0f, ControlMode::Disabled};
}

static RegulationResult runFillPhase(const ControlTickInput& input) {
    const FillPolicy policy = fillPolicy(s_runtime.profile);
    const bool pressurized =
        input.pressure_bar >= policy.handoff_pressure_bar;
    const bool timed_out = input.shot_time_ms >= policy.maximum_duration_ms;

    RegulationResult result = {
        CONTROL_POLICY.fill_duty,
        CONTROL_POLICY.fill_reported_command_bar,
        ControlMode::Pressure,
    };
    if (pressurized || timed_out) {
        s_runtime.cascade.handoff(
            input.pressure_bar,
            CONTROL_POLICY.fill_duty,
            input.flow1_ml_s);
        if (policy.disarm_preinfusion_cap) {
            s_runtime.cascade.disarmPreinfusion();
        }
        s_runtime.shot_phase = ShotPhase::Regulate;
        s_runtime.regulate_start_ms = input.now_ms;
        s_runtime.profile_stage_index = 0;
        s_runtime.profile_stage_last_index = -1;
    }
    return result;
}

static RegulationResult runRegulatedPhase(const ControlTickInput& input) {
    ControlMode mode = ControlMode::Disabled;
    switch (s_runtime.profile) {
        case BrewProfile::Standard:
            // The standard profile always pressure-tracks its configured target.
            mode = ControlMode::Pressure;
            break;
        case BrewProfile::FixedPressure:
            // Fixed pressure bypasses the dynamic stage sequencer.
            mode = ControlMode::Pressure;
            break;
        case BrewProfile::FixedFlow:
            // Fixed flow uses the same cascade with the flow-domain input.
            mode = ControlMode::FlowRate;
            break;
        case BrewProfile::Dynamic: {
            // Dynamic stages select the target/mode first; regulation remains common.
            const ProfileDefs::State state = {
                .timeElapsedMs =
                    input.now_ms - s_runtime.regulate_start_ms,
                .dt_s = input.dt_s,
                .currPressure = input.pressure_bar,
                .setPressure = s_runtime.setpoint_pressure,
                .currFlowRate = input.flow1_ml_s,
                .setFlowRate = s_runtime.setpoint_flow_rate,
            };
            processDynamic(state);
            mode = s_runtime.control_mode;
            break;
        }
    }

    switch (mode) {
        case ControlMode::FlowRate:
            if (s_runtime.profile == BrewProfile::Dynamic) {
                s_runtime.previous_profile_setpoint = 0.0f;
            }
            return runCascade(
                ControlMode::FlowRate,
                s_runtime.setpoint_flow_rate,
                input);
        case ControlMode::Pressure:
            if (s_runtime.profile != BrewProfile::Dynamic ||
                s_runtime.setpoint_pressure >
                    CONTROL_POLICY.enabled_pressure_floor_bar) {
                if (s_runtime.profile == BrewProfile::Dynamic &&
                    s_runtime.setpoint_pressure -
                            s_runtime.previous_profile_setpoint >
                                CONTROL_POLICY.dynamic_pressure_step_bar &&
                    s_runtime.setpoint_pressure - input.pressure_bar >
                            CONTROL_POLICY.dynamic_pressure_gap_bar) {
                    s_runtime.cascade.armPreinfusion();
                }
                if (s_runtime.profile == BrewProfile::Dynamic) {
                    s_runtime.previous_profile_setpoint =
                        s_runtime.setpoint_pressure;
                }
                return runCascade(
                    ControlMode::Pressure,
                    s_runtime.setpoint_pressure,
                    input);
            }
            // An inactive Dynamic pressure stage uses the disabled path below.
            [[fallthrough]];
        case ControlMode::Disabled:
            break;
    }
    return runCascade(
        ControlMode::Disabled,
        0.0f,
        input);
}

static void recordControlTick(
    const ControlTickInput& input,
    uint64_t tick_end_us,
    const RegulationResult& regulation) {
    const float feasible_ref = s_runtime.cascade.feasibleReference();
    const float compliance = s_runtime.cascade.complianceEstimate();
    const float conductance = s_runtime.cascade.conductanceEstimate();
#if CONFIG_ENABLE_CONTROL_API
    const float integrator = s_runtime.cascade.integrator();
    const float feed_forward =
        s_runtime.cascade.conductanceFeedforward() * feasible_ref;
    const uint8_t condition = s_runtime.cascade.conditionCode();
#endif

    portENTER_CRITICAL(&s_runtime.observation_mux);
    s_runtime.observation.timestamp_us = tick_end_us;
    s_runtime.observation.dt_us = input.dt_us;
    s_runtime.observation.execution_us =
        static_cast<uint32_t>(tick_end_us - input.start_us);
    s_runtime.observation.sequence++;
    s_runtime.observation.overrun_total = input.overrun_total;
    s_runtime.observation.setpoint = s_runtime.setpoint_pressure;
    s_runtime.observation.command = regulation.command;
    s_runtime.observation.measured_pressure = input.pressure_bar;
    s_runtime.observation.feasible_ref = feasible_ref;
    s_runtime.observation.compliance = compliance;
    s_runtime.observation.conductance = conductance;
    s_runtime.observation.duty = regulation.duty;
    s_runtime.observation.profile = static_cast<uint8_t>(s_runtime.profile);
    s_runtime.observation.phase = static_cast<uint8_t>(s_runtime.shot_phase);
    s_runtime.observation.submode =
        regulation.mode == ControlMode::FlowRate ? 1u : 0u;
    s_runtime.observation.active = true;

    if (s_runtime.shot_phase == ShotPhase::Regulate) {
        s_runtime.metrics_valid = true;
    }
    portEXIT_CRITICAL(&s_runtime.observation_mux);

    if (input.pressure_bar > s_runtime.peak_pressure_bar) {
        s_runtime.peak_pressure_bar = input.pressure_bar;
    }
#if CONFIG_ENABLE_CONTROL_API
    const Capture::ShotSample shot_sample = {
        .command_bar = regulation.command,
        .pressure_bar = input.pressure_bar,
        .feasible_ref_bar = feasible_ref,
        .compliance = compliance,
        .conductance = conductance,
        .duty = regulation.duty,
        .flow1_ml_s = input.flow1_ml_s,
        .integrator_ml_s = integrator,
        .feed_forward_ml_s = feed_forward,
        .flow2_ml_s = input.flow2_ml_s,
        .condition_code = condition,
    };
    Capture::addShotSample(shot_sample);
#endif

    if (s_runtime.shot_phase != ShotPhase::Regulate) {
        return;
    }

    s_runtime.shot_accumulator.pressure_bar += input.pressure_bar;
    s_runtime.shot_accumulator.conductance += conductance;
    s_runtime.shot_accumulator.duty += regulation.duty;
    s_runtime.shot_accumulator.regulated_ticks++;
    if (input.pressure_bar > 2.0f &&
        input.flow1_ml_s >
            CONTROL_POLICY.channel_flow_factor * conductance *
                input.pressure_bar +
            CONTROL_POLICY.channel_flow_offset_ml_s) {
        s_runtime.shot_accumulator.channel_ticks++;
    }
    if (regulation.duty >= 0.98f) {
        s_runtime.shot_accumulator.saturated_ticks++;
    }
}

static void controlLoopTask(void* pv) {
    (void)pv;
    while (true) {
        const uint32_t pending_ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        ControlTickInput input = {};
        input.start_us = esp_timer_get_time();

        portENTER_CRITICAL(&s_runtime.observation_mux);
        if (pending_ticks > 1) {
            s_runtime.observation.overrun_total += pending_ticks - 1;
        }
        const uint32_t overrun_total =
            s_runtime.observation.overrun_total;
        portEXIT_CRITICAL(&s_runtime.observation_mux);

        if (!s_runtime.run || !IO::isLeverPulled()) {
            portENTER_CRITICAL(&s_runtime.observation_mux);
            s_runtime.observation.active = false;
            s_runtime.observation.overrun_total = overrun_total;
            portEXIT_CRITICAL(&s_runtime.observation_mux);
            continue;
        }

        input.now_ms = millis();
        input.shot_time_ms = input.now_ms - s_runtime.start_time_ms;
        input.dt_us = s_runtime.last_timestamp_us == 0
            ? 0
            : static_cast<uint32_t>(
                input.start_us - s_runtime.last_timestamp_us);
        input.overrun_total = overrun_total;
        s_runtime.last_timestamp_us = input.start_us;
        input.dt_s = static_cast<float>(input.dt_us) * 0.000001f;
        input.pressure_bar = SensorSampler::getPressureUnfiltered();
        input.flow1_ml_s = SensorSampler::getFlowRate();
        input.flow2_ml_s = SensorSampler::getFlow2Rate();

        // Short pressure dropouts hold the last pump command. A sustained dropout
        // is a real sensor fault: fail safe, reset the controller, and end the shot.
        if (!SensorSampler::isPressureValid()) {
            if (++s_runtime.invalid_pressure_ticks >=
                CONTROL_POLICY.max_invalid_pressure_ticks) {
                IO::setPump(false);
                s_runtime.cascade.reset();
                s_runtime.shot_phase = ShotPhase::Fill;
                s_runtime.run = false;
                s_runtime.trigger_brew_end = true;
#if CONFIG_ENABLE_CONTROL_API
                s_runtime.abort_reason =
                    Capture::ShotAbortReason::PressureInvalid;
#endif
                Debug.println(
                    "BrewControl: aborting shot - pressure invalid (sustained)");
            }
            portENTER_CRITICAL(&s_runtime.observation_mux);
            s_runtime.observation.active = false;
            s_runtime.observation.overrun_total = overrun_total;
            portEXIT_CRITICAL(&s_runtime.observation_mux);
            continue;
        }
        s_runtime.invalid_pressure_ticks = 0;

        RegulationResult regulation = {};
        switch (s_runtime.shot_phase) {
            case ShotPhase::Fill:
                regulation = runFillPhase(input);
                break;
            case ShotPhase::Regulate:
                regulation = runRegulatedPhase(input);
                break;
            case ShotPhase::Inactive:
                regulation = {
                    0.0f,
                    0.0f,
                    ControlMode::Disabled,
                };
                break;
        }

        // The cascade is the sole actuator authority. This near-OPV cut is only
        // a catastrophic backstop; normal pressure limiting remains in the cascade.
        if (s_runtime.shot_phase == ShotPhase::Regulate &&
            input.pressure_bar > CONTROL_POLICY.cascade_hardcut_bar) {
            regulation.duty = 0.0f;
        }

        // A stop can arrive while this tick is calculating.
        if (s_runtime.run) {
            IO::setPumpDuty(regulation.duty);
        }

        recordControlTick(
            input,
            esp_timer_get_time(),
            regulation);
    }
}

static void selectProfile(BrewProfile profile) {
    s_runtime.profile = profile;
    s_runtime.cascade.reset();
    s_runtime.shot_phase = ShotPhase::Fill;

    switch (profile) {
        case BrewProfile::FixedPressure:
            s_runtime.control_mode = ControlMode::Pressure;
            setPressure(param_brewPressure.value());
            Debug.println("Brew profile: Fixed Pressure");
            break;
        case BrewProfile::FixedFlow:
            s_runtime.control_mode = ControlMode::FlowRate;
            setFlowRate(param_brewFlowRate.value());
            Debug.println("Brew profile: Fixed Flow");
            break;
        case BrewProfile::Dynamic:
            s_runtime.control_mode = ControlMode::Pressure;
            Debug.println("Brew profile: Dynamic");
            break;
        case BrewProfile::Standard:
            s_runtime.control_mode = ControlMode::Pressure;
            setPressure(param_brewPressure.value());
            Debug.println("Brew profile: Built-In");
            break;
    }
}

bool setProfile(const std::string& profileName) {
    if (profileName == "Built-In") {
        selectProfile(BrewProfile::Standard);
        s_runtime.dynamic_profile_name = profileName;
        return true;
    }
    if (profileName == "Fixed Pressure") {
        selectProfile(BrewProfile::FixedPressure);
        s_runtime.dynamic_profile_name = profileName;
        return true;
    }
    if (profileName == "Fixed Flow") {
        selectProfile(BrewProfile::FixedFlow);
        s_runtime.dynamic_profile_name = profileName;
        return true;
    }

    for (const auto& item : BrewProfiles::getProfiles()) {
        const auto name = std::get<0>(item);
        const auto profile = std::get<1>(item);
        if (name == profileName) {
            selectProfile(BrewProfile::Dynamic);
            s_runtime.dynamic_profile = profile;
            s_runtime.dynamic_profile_name = profileName;
            Debug.printf("Brew profile: %s\n", profileName.c_str());
            return true;
        }
    }

    Debug.printf("ERROR: Profile '%s' not known\n", profileName.c_str());
    return false;
}

void start() {
    Debug.println("Start brew profile");

    s_runtime.run = true;
    s_runtime.profile_stage_index = 0;
    s_runtime.profile_stage_last_index = -1;
    s_runtime.start_time_ms = millis();
    s_runtime.last_timestamp_us = 0;
    s_runtime.trigger_brew_end = false;
    s_runtime.invalid_pressure_ticks = 0;
    portENTER_CRITICAL(&s_runtime.observation_mux);
    s_runtime.metrics_valid = false;
    portEXIT_CRITICAL(&s_runtime.observation_mux);
    s_runtime.cascade.reset();
    s_runtime.previous_profile_setpoint = 0.0f;
    s_runtime.shot_phase = ShotPhase::Fill;
    s_runtime.regulate_start_ms = 0;
    s_runtime.shot_accumulator = {};
    // Clear the controller-facing sliding flow-rate history so this shot's handoff/estimator does
    // not inherit the previous shot's flow window (audit 2026-08-28).
    SensorSampler::resetFlowRateHistory();

#if CONFIG_ENABLE_CONTROL_API
    // Begin a fresh in-RAM shot snapshot (auto-captured every shot).
    s_runtime.shot_id++;
    s_runtime.abort_reason = Capture::ShotAbortReason::LeverRelease;
    Capture::beginShot(
        s_runtime.shot_id,
        static_cast<uint8_t>(s_runtime.profile),
        s_runtime.setpoint_pressure,
        esp_timer_get_time());
#endif
    s_runtime.peak_pressure_bar = 0.0f;

    // Immediately turn on pump for responsiveness
    // PID will take over when it gets to it
    IO::setPump(true);

    // NOTE: do NOT pre-run the profile stage machine here. It used to be called with fabricated
    // sensor state (currPressure=0, dt=0), which prematurely activated the first stage(s) against
    // fake pressure -- e.g. Slayer's Conditional(P<2) always passed at P=0, activating SetFlowRate
    // before the FILL phase and leaving a stale flow mode/target. The profile now starts cleanly at
    // the FILL->REGULATE handoff (index reset there) using REAL measured pressure.
}

void stop() {
    // Stop control loop
    s_runtime.run = false;

    // Immediately turn off pump for responsiveness
    IO::setPump(false);

    // Freeze the in-RAM shot snapshot for post-shot analysis (pull via the automation API).
    const uint32_t preinfuse_ms =
        s_runtime.regulate_start_ms > s_runtime.start_time_ms
            ? s_runtime.regulate_start_ms - s_runtime.start_time_ms
            : 0u;
    // Net group volume (flow1 - flow2) for the recorded shot summary -- what was actually delivered
    // to the head, not raw pump throughput (which over-reports when the OPV returns flow).
    const float volume_ml = SensorSampler::getNetGroupVolume();
#if CONFIG_ENABLE_CONTROL_API
    Capture::freezeShot(
        esp_timer_get_time(),
        preinfuse_ms,
        s_runtime.peak_pressure_bar,
        volume_ml,
        static_cast<uint8_t>(s_runtime.shot_phase),
        s_runtime.abort_reason);
#endif

    // Publish the Home Assistant shot summary (only for a real regulated shot).
    if (s_runtime.shot_accumulator.regulated_ticks >
        CONTROL_POLICY.minimum_summary_ticks) {
        BrewControl::ShotSummary summary = {};
        summary.valid = true;
        summary.duration_s =
            static_cast<float>(millis() - s_runtime.start_time_ms) * 0.001f;
        summary.preinfuse_s = static_cast<float>(preinfuse_ms) * 0.001f;
        summary.volume_ml = volume_ml;
        summary.peak_pressure_bar = s_runtime.peak_pressure_bar;
        summary.avg_pressure_bar = static_cast<float>(
            s_runtime.shot_accumulator.pressure_bar /
            s_runtime.shot_accumulator.regulated_ticks);
        summary.avg_conductance = static_cast<float>(
            s_runtime.shot_accumulator.conductance /
            s_runtime.shot_accumulator.regulated_ticks);
        summary.avg_pump_effort_pct = static_cast<float>(
            s_runtime.shot_accumulator.duty * 100.0 /
            s_runtime.shot_accumulator.regulated_ticks);
        summary.channeled =
            s_runtime.shot_accumulator.channel_ticks * 100u >=
            s_runtime.shot_accumulator.regulated_ticks *
                CONTROL_POLICY.channel_threshold_percent;
        summary.pump_saturated =
            s_runtime.shot_accumulator.saturated_ticks * 100u >=
            s_runtime.shot_accumulator.regulated_ticks *
                CONTROL_POLICY.saturation_threshold_percent;
        portENTER_CRITICAL(&s_runtime.summary_mux);
        s_runtime.last_summary = summary;
        portEXIT_CRITICAL(&s_runtime.summary_mux);
    }
    s_runtime.shot_phase = ShotPhase::Inactive;

    Debug.println("Stop brew profile");
}

ShotSummary getLastShotSummary() {
    portENTER_CRITICAL(&s_runtime.summary_mux);
    const ShotSummary s = s_runtime.last_summary;
    portEXIT_CRITICAL(&s_runtime.summary_mux);
    return s;
}

bool isProfileComplete() {
    return s_runtime.trigger_brew_end;
}

BrewProfile getSelectedProfile() {
    return s_runtime.profile;
}

std::string getProfileString() {
    switch (s_runtime.profile) {
        case BrewProfile::Standard:
            return "Built-In";
        case BrewProfile::FixedPressure:
            return "Fixed Pressure";
        case BrewProfile::FixedFlow:
            return "Fixed Flow";
        case BrewProfile::Dynamic:
            return s_runtime.dynamic_profile_name;
    }
    return "Built-In";
}

std::vector<std::string> getAvailableProfiles() {
    std::vector<std::string> profileNames = {
        "Built-In",
        "Fixed Pressure",
        "Fixed Flow",
    };
    for (const auto& el : BrewProfiles::getProfiles()) {
        profileNames.push_back(std::get<0>(el));
    }
    return profileNames;
}

BrewMetrics getMetrics() {
    portENTER_CRITICAL(&s_runtime.observation_mux);
    const ControlObservation observation = s_runtime.observation;
    const bool valid = s_runtime.metrics_valid;
    portEXIT_CRITICAL(&s_runtime.observation_mux);

    BrewMetrics metrics = {};
    if (valid) {
        metrics.deviation =
            observation.command - observation.measured_pressure;
        metrics.effort = observation.duty;
        metrics.conductance = observation.conductance;
        metrics.pressure_target = observation.command;
        metrics.u = observation.duty;
        metrics.stable = true;
    }
    return metrics;
}

float getCurrentSetpoint() {
    return s_runtime.setpoint_pressure;
}

ControlObservation getControlObservation() {
    portENTER_CRITICAL(&s_runtime.observation_mux);
    const ControlObservation observation = s_runtime.observation;
    portEXIT_CRITICAL(&s_runtime.observation_mux);
    return observation;
}

void initControlLoop()
{
    // Note: Task must be high priority since we must make the sampling intervals
    xTaskCreatePinnedToCore(
        controlLoopTask,
        "BrewControl",
        3 * 1024,
        nullptr,
        TASK_PRIORITY_BREW_CONTROL,
        &s_runtime.task,
        CORE1);

}

}
