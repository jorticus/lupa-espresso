#pragma once

#include <stddef.h>
#include <stdint.h>

namespace Capture {

static constexpr uint8_t API_VERSION = 1;
static constexpr uint8_t SCHEMA_VERSION = 3;
static constexpr uint8_t FRAME_TYPE_SAMPLE = 1;
static constexpr size_t HEADER_SIZE = 48;
static constexpr size_t PAYLOAD_SIZE = 316;
static constexpr size_t FRAME_SIZE = HEADER_SIZE + PAYLOAD_SIZE;
static constexpr size_t RING_CAPACITY = 8;

enum FrameFlags : uint32_t {
    PressureValid = 1u << 0,
    PressureFresh = 1u << 1,
    PressureFilterReady = 1u << 2,
    HxTemperatureValid = 1u << 3,
    HxTemperatureFresh = 1u << 4,
    HxTemperatureFilterReady = 1u << 5,
    BoilerTemperatureValid = 1u << 6,
    BoilerTemperatureFresh = 1u << 7,
    BoilerTemperatureFilterReady = 1u << 8,
    Flow1Valid = 1u << 9,
    Flow1Fresh = 1u << 10,
    Flow1Overflow = 1u << 11,
    Flow2Valid = 1u << 12,
    Flow2Fresh = 1u << 13,
    Flow2Overflow = 1u << 14,
    CaptureActive = 1u << 15,
    ControlActive = 1u << 16,
    NetFlowValid = 1u << 17,
    CaptureFinal = 1u << 18,
};

enum InterlockFlags : uint16_t {
    ReservoirLowRaw = 1u << 0,
    ReservoirLowEffective = 1u << 1,
    ReservoirDebounceValid = 1u << 2,
    BoilerLowRaw = 1u << 3,
    BoilerLowEffective = 1u << 4,
    BoilerDebounceValid = 1u << 5,
    BoilerLowAvailable = 1u << 6,
    LeverPulled = 1u << 7,
};

enum OutputFlags : uint16_t {
    PumpGateActive = 1u << 0,
    HeaterPinActive = 1u << 1,
    FillSolenoidRequested = 1u << 2,
    FillSolenoidApplied = 1u << 3,
    FailsafeActive = 1u << 4,
};

enum class PumpDeliveryQuality : uint8_t {
    Unknown = 0,
    GateCommandOnly = 1,
    InferredNominal50Hz = 2,
    Measured = 3,
};

enum class CapturePhase : uint8_t {
    Idle = 0,
    Active = 1,
    Stopping = 2,
    Completed = 3,
};

enum class CaptureStopReason : uint8_t {
    None = 0,
    Requested = 1,
    Deadline = 2,
};

enum class EventType : uint8_t {
    CaptureStarted = 1,
    CaptureStopped = 2,
};

struct Frame {
    uint32_t flags;
    uint64_t boot_id;
    uint64_t run_id;
    uint32_t acquisition_sequence;
    uint32_t capture_sequence;
    uint64_t sampler_timestamp_us;
    uint64_t pressure_timestamp_us;
    uint64_t rtd1_timestamp_us;
    uint64_t rtd2_timestamp_us;
    uint64_t control_timestamp_us;
    uint64_t actuator_timestamp_us;
    uint64_t flow1_window_start_us;
    uint64_t flow1_window_end_us;
    uint64_t flow1_first_edge_us;
    uint64_t flow1_last_edge_us;
    uint64_t flow2_window_start_us;
    uint64_t flow2_window_end_us;
    uint64_t flow2_first_edge_us;
    uint64_t flow2_last_edge_us;
    uint32_t acquisition_dt_us;
    uint32_t control_dt_us;
    uint32_t control_execution_us;
    uint32_t missed_sampler_ticks;
    uint32_t control_overrun_total;
    uint32_t capture_overrun_total;
    uint32_t network_drop_total;
    int32_t pressure_raw_counts;
    float pressure_raw_absolute_bar;
    float pressure_filtered_bar;
    float flow1_raw_edge_frequency_hz;
    float flow1_logical_frequency_hz;
    float flow1_calibrated_ml_s;
    float flow1_total_ml;
    float flow2_raw_edge_frequency_hz;
    float flow2_logical_frequency_hz;
    float flow2_calibrated_ml_s;
    float flow2_total_ml;
    float net_flow_ml_s;
    float total_flow_volume_ml;
    uint16_t rtd1_raw_code;
    uint16_t rtd2_raw_code;
    uint32_t flow1_raw_edge_count;
    uint32_t flow1_logical_pulse_count;
    uint32_t flow1_window_duration_us;
    uint32_t flow2_raw_edge_count;
    uint32_t flow2_logical_pulse_count;
    uint32_t flow2_window_duration_us;
    float rtd1_raw_temperature_c;
    float rtd1_filtered_temperature_c;
    float rtd2_raw_temperature_c;
    float rtd2_filtered_temperature_c;
    float pump_requested_fraction;
    float pump_applied_fraction;
    float heater_requested_fraction;
    float brew_setpoint;
    uint8_t machine_state;
    uint8_t fault_state;
    uint8_t brew_profile;
    uint8_t pump_delivery_quality;
    uint16_t interlock_flags;
    uint16_t output_flags;
    uint32_t heater_window_id;
    uint64_t heater_window_start_us;
    uint32_t heater_scheduled_on_us;
    uint32_t heater_period_us;
    uint32_t control_sequence;
    uint32_t flow1_overflow_total;
    uint32_t flow2_overflow_total;
    uint32_t state_revision;
    float brew_command;
    float feasible_ref_bar;
    float compliance_est;
    float conductance_est;
    uint8_t brew_phase;
    uint8_t brew_submode;
    uint8_t reserved_v2[2];
};

struct LatestStatus {
    uint32_t flags;
    uint32_t acquisition_sequence;
    uint32_t capture_sequence;
    uint32_t missed_sampler_ticks;
    uint32_t control_overrun_total;
};

struct CaptureStatus {
    CapturePhase phase;
    CaptureStopReason stop_reason;
    uint64_t run_id;
    uint64_t started_us;
    uint64_t deadline_us;
    uint64_t stopped_us;
    uint32_t start_sequence;
    uint32_t last_sequence;
    uint32_t state_revision;
    uint32_t capture_overrun_at_start;
    uint32_t network_drop_at_start;
};

struct Event {
    EventType type;
    CaptureStopReason reason;
    uint64_t timestamp_us;
    uint64_t run_id;
    uint32_t capture_sequence;
    uint32_t state_revision;
};

static constexpr uint16_t SHOT_CAPACITY = 300;
static constexpr uint8_t SHOT_CHANNELS = 11;
static constexpr uint8_t SHOT_SNAPSHOT_VERSION = 4;
static constexpr size_t SHOT_HEADER_SIZE = 64;
static constexpr size_t SHOT_WIRE_SIZE =
    SHOT_HEADER_SIZE + static_cast<size_t>(SHOT_CAPACITY) * SHOT_CHANNELS * 2;

enum Channel : uint8_t {
    ChannelCommand = 0,
    ChannelPressure = 1,
    ChannelFeasibleReference = 2,
    ChannelCompliance = 3,
    ChannelConductance = 4,
    ChannelDuty = 5,
    ChannelFlow1 = 6,
    ChannelIntegrator = 7,
    ChannelFeedForward = 8,
    ChannelFlow2 = 9,
    ChannelCondition = 10,
};

enum class ShotAbortReason : uint8_t {
    None = 0,
    LeverRelease = 1,
    PressureInvalid = 2,
    Other = 3,
};

struct ShotSample {
    float command_bar;
    float pressure_bar;
    float feasible_ref_bar;
    float compliance;
    float conductance;
    float duty;
    float flow1_ml_s;
    float integrator_ml_s;
    float feed_forward_ml_s;
    float flow2_ml_s;
    uint8_t condition_code;
};

}
