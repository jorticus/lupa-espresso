#pragma once

#include <stdint.h>

namespace IO {

    struct OutputSnapshot {
        uint64_t application_timestamp_us;
        float pump_requested_fraction;
        float pump_applied_fraction;
        float heater_requested_fraction;
        bool pump_gate_active;
        bool heater_pin_active;
        bool fill_solenoid_requested;
        bool fill_solenoid_applied;
        bool failsafe_active;
        uint32_t heater_window_id;
        uint64_t heater_window_start_us;
        uint32_t heater_scheduled_on_us;
        uint32_t heater_period_us;
        uint8_t pump_delivery_quality;
    };

    struct InterlockSnapshot {
        bool reservoir_low_raw;
        bool reservoir_low_effective;
        bool reservoir_debounce_valid;
        bool boiler_low_raw;
        bool boiler_low_effective;
        bool boiler_debounce_valid;
        bool boiler_low_available;
        bool lever_pulled;
    };

    OutputSnapshot getOutputSnapshot();
    InterlockSnapshot getInterlockSnapshot();
}
