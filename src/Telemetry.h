#pragma once

#include "PulseCounter.h"

namespace Telemetry {

/// @brief Sampler-owned values needed to compose one capture frame.
struct Sample {
    uint32_t acquisition_sequence;
    uint32_t acquisition_dt_us;
    uint32_t missed_sampler_ticks;
    uint64_t sampler_timestamp_us;
    uint64_t pressure_timestamp_us;
    uint64_t hx_timestamp_us;
    uint64_t boiler_timestamp_us;
    int32_t pressure_raw_counts;
    float pressure_raw_absolute_bar;
    float pressure_filtered_bar;
    float flow1_calibrated_ml_s;
    float flow1_total_ml;
    float flow2_calibrated_ml_s;
    float flow2_total_ml;
    float total_flow_volume_ml;
    uint16_t hx_raw_code;
    uint16_t boiler_raw_code;
    float hx_raw_temperature_c;
    float hx_filtered_temperature_c;
    float boiler_raw_temperature_c;
    float boiler_filtered_temperature_c;
    bool pressure_valid;
    bool pressure_filter_ready;
    bool hx_valid;
    bool hx_filter_ready;
    bool boiler_valid;
    bool boiler_filter_ready;
};

/// @brief Publish one complete sample tick into the capture ring.
bool publishSampleTick(
    const Sample& sample,
    const PulseCounterApi::Window& flow1,
    const PulseCounterApi::Window& flow2);

} // namespace Telemetry
