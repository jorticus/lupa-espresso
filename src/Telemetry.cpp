#include "Telemetry.h"
#include "config.h"

#if CONFIG_ENABLE_CONTROL_API
#include <esp_timer.h>

#include "BrewControl.h"
#include "Capture.h"
#include "IO.h"
#include "IODiagnostics.h"
#include "StateMachine.h"

namespace {

static constexpr uint64_t SENSOR_FRESHNESS_US = 250000;

bool isFresh(uint64_t now_us, uint64_t timestamp_us) {
    return timestamp_us != 0 &&
        now_us >= timestamp_us &&
        now_us - timestamp_us <= SENSOR_FRESHNESS_US;
}

void populateSensorFields(
    Capture::Frame& frame,
    const Telemetry::Sample& sample,
    const PulseCounterApi::Window& flow1,
    const PulseCounterApi::Window& flow2,
    uint64_t publication_timestamp_us) {
    frame.acquisition_sequence = sample.acquisition_sequence;
    frame.sampler_timestamp_us = sample.sampler_timestamp_us;
    frame.pressure_timestamp_us = sample.pressure_timestamp_us;
    frame.rtd1_timestamp_us = sample.hx_timestamp_us;
    frame.rtd2_timestamp_us = sample.boiler_timestamp_us;
    frame.flow1_window_start_us = flow1.window_start_us;
    frame.flow1_window_end_us = flow1.window_end_us;
    frame.flow1_first_edge_us = flow1.first_edge_us;
    frame.flow1_last_edge_us = flow1.last_edge_us;
    frame.flow2_window_start_us = flow2.window_start_us;
    frame.flow2_window_end_us = flow2.window_end_us;
    frame.flow2_first_edge_us = flow2.first_edge_us;
    frame.flow2_last_edge_us = flow2.last_edge_us;
    frame.acquisition_dt_us = sample.acquisition_dt_us;
    frame.missed_sampler_ticks = sample.missed_sampler_ticks;

    frame.pressure_raw_counts = sample.pressure_raw_counts;
    frame.pressure_raw_absolute_bar = sample.pressure_raw_absolute_bar;
    frame.pressure_filtered_bar = sample.pressure_filtered_bar;

    frame.flow1_raw_edge_frequency_hz = flow1.raw_edge_frequency_hz;
    frame.flow1_logical_frequency_hz = flow1.logical_frequency_hz;
    frame.flow1_calibrated_ml_s = sample.flow1_calibrated_ml_s;
    frame.flow1_total_ml = sample.flow1_total_ml;
    frame.flow2_raw_edge_frequency_hz = flow2.raw_edge_frequency_hz;
    frame.flow2_logical_frequency_hz = flow2.logical_frequency_hz;
    frame.flow2_calibrated_ml_s = sample.flow2_calibrated_ml_s;
    frame.flow2_total_ml = sample.flow2_total_ml;
    frame.net_flow_ml_s =
        sample.flow1_calibrated_ml_s - sample.flow2_calibrated_ml_s;
    frame.total_flow_volume_ml = sample.total_flow_volume_ml;

    frame.rtd1_raw_code = sample.hx_raw_code;
    frame.rtd2_raw_code = sample.boiler_raw_code;
    frame.flow1_raw_edge_count = flow1.raw_edge_count;
    frame.flow1_logical_pulse_count = flow1.logical_pulse_count;
    frame.flow1_window_duration_us = flow1.window_duration_us;
    frame.flow2_raw_edge_count = flow2.raw_edge_count;
    frame.flow2_logical_pulse_count = flow2.logical_pulse_count;
    frame.flow2_window_duration_us = flow2.window_duration_us;
    frame.rtd1_raw_temperature_c = sample.hx_raw_temperature_c;
    frame.rtd1_filtered_temperature_c = sample.hx_filtered_temperature_c;
    frame.rtd2_raw_temperature_c = sample.boiler_raw_temperature_c;
    frame.rtd2_filtered_temperature_c = sample.boiler_filtered_temperature_c;

    if (sample.pressure_valid) frame.flags |= Capture::PressureValid;
    if (isFresh(publication_timestamp_us, sample.pressure_timestamp_us)) {
        frame.flags |= Capture::PressureFresh;
    }
    if (sample.pressure_filter_ready) {
        frame.flags |= Capture::PressureFilterReady;
    }

    if (sample.hx_valid) frame.flags |= Capture::HxTemperatureValid;
    if (isFresh(publication_timestamp_us, sample.hx_timestamp_us)) {
        frame.flags |= Capture::HxTemperatureFresh;
    }
    if (sample.hx_filter_ready) {
        frame.flags |= Capture::HxTemperatureFilterReady;
    }

    if (sample.boiler_valid) frame.flags |= Capture::BoilerTemperatureValid;
    if (isFresh(publication_timestamp_us, sample.boiler_timestamp_us)) {
        frame.flags |= Capture::BoilerTemperatureFresh;
    }
    if (sample.boiler_filter_ready) {
        frame.flags |= Capture::BoilerTemperatureFilterReady;
    }

    if (flow1.valid) frame.flags |= Capture::Flow1Valid;
    if (flow1.fresh) frame.flags |= Capture::Flow1Fresh;
    if (flow1.overflow) frame.flags |= Capture::Flow1Overflow;
    if (flow2.valid) frame.flags |= Capture::Flow2Valid;
    if (flow2.fresh) frame.flags |= Capture::Flow2Fresh;
    if (flow2.overflow) frame.flags |= Capture::Flow2Overflow;
    if (flow1.valid && flow2.valid) frame.flags |= Capture::NetFlowValid;

    frame.flow1_overflow_total = flow1.overflow_total;
    frame.flow2_overflow_total = flow2.overflow_total;
}

void populateControlFields(Capture::Frame& frame) {
    const BrewControl::ControlObservation control =
        BrewControl::getControlObservation();
    frame.control_timestamp_us = control.timestamp_us;
    frame.control_dt_us = control.dt_us;
    frame.control_execution_us = control.execution_us;
    frame.control_sequence = control.sequence;
    frame.control_overrun_total = control.overrun_total;
    frame.brew_setpoint = BrewControl::getCurrentSetpoint();
    frame.brew_profile = static_cast<uint8_t>(
        BrewControl::getSelectedProfile());
    frame.brew_command = control.command;
    frame.feasible_ref_bar = control.feasible_ref;
    frame.compliance_est = control.compliance;
    frame.conductance_est = control.conductance;
    frame.brew_phase = control.phase;
    frame.brew_submode = control.submode;
    if (control.active) frame.flags |= Capture::ControlActive;
}

void populateOutputFields(Capture::Frame& frame) {
    const IO::OutputSnapshot outputs = IO::getOutputSnapshot();
    frame.actuator_timestamp_us = outputs.application_timestamp_us;
    frame.pump_requested_fraction = outputs.pump_requested_fraction;
    frame.pump_applied_fraction = outputs.pump_applied_fraction;
    frame.heater_requested_fraction = outputs.heater_requested_fraction;
    frame.pump_delivery_quality = outputs.pump_delivery_quality;
    frame.heater_window_id = outputs.heater_window_id;
    frame.heater_window_start_us = outputs.heater_window_start_us;
    frame.heater_scheduled_on_us = outputs.heater_scheduled_on_us;
    frame.heater_period_us = outputs.heater_period_us;
    if (outputs.pump_gate_active) frame.output_flags |= Capture::PumpGateActive;
    if (outputs.heater_pin_active) frame.output_flags |= Capture::HeaterPinActive;
    if (outputs.fill_solenoid_requested) {
        frame.output_flags |= Capture::FillSolenoidRequested;
    }
    if (outputs.fill_solenoid_applied) {
        frame.output_flags |= Capture::FillSolenoidApplied;
    }
    if (outputs.failsafe_active) {
        frame.output_flags |= Capture::FailsafeActive;
    }
}

void populateInterlockFields(Capture::Frame& frame) {
    const IO::InterlockSnapshot interlocks = IO::getInterlockSnapshot();
    if (interlocks.reservoir_low_raw) {
        frame.interlock_flags |= Capture::ReservoirLowRaw;
    }
    if (interlocks.reservoir_low_effective) {
        frame.interlock_flags |= Capture::ReservoirLowEffective;
    }
    if (interlocks.reservoir_debounce_valid) {
        frame.interlock_flags |= Capture::ReservoirDebounceValid;
    }
    if (interlocks.boiler_low_raw) {
        frame.interlock_flags |= Capture::BoilerLowRaw;
    }
    if (interlocks.boiler_low_effective) {
        frame.interlock_flags |= Capture::BoilerLowEffective;
    }
    if (interlocks.boiler_debounce_valid) {
        frame.interlock_flags |= Capture::BoilerDebounceValid;
    }
    if (interlocks.boiler_low_available) {
        frame.interlock_flags |= Capture::BoilerLowAvailable;
    }
    if (interlocks.lever_pulled) {
        frame.interlock_flags |= Capture::LeverPulled;
    }
}

void populateStateFields(Capture::Frame& frame) {
    const State::Snapshot state = State::getSnapshot();
    frame.machine_state = static_cast<uint8_t>(state.machine_state);
    frame.fault_state = static_cast<uint8_t>(state.fault_state);
}

} // namespace

namespace Telemetry {

bool publishSampleTick(
    const Sample& sample,
    const PulseCounterApi::Window& flow1,
    const PulseCounterApi::Window& flow2) {
    Capture::Frame* frame = Capture::reserveFrame();
    if (frame == nullptr) {
        return false;
    }

    const uint64_t publication_timestamp_us = esp_timer_get_time();
    populateSensorFields(
        *frame,
        sample,
        flow1,
        flow2,
        publication_timestamp_us);
    populateControlFields(*frame);
    populateOutputFields(*frame);
    populateInterlockFields(*frame);
    populateStateFields(*frame);

    return Capture::commitFrame(frame);
}

} // namespace Telemetry
#endif
