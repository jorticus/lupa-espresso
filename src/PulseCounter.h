#pragma once

#include <stdint.h>
#include <freertos/FreeRTOS.h>

namespace PulseCounterApi {
struct Window {
    uint64_t window_start_us;
    uint64_t window_end_us;
    uint64_t first_edge_us;
    uint64_t last_edge_us;
    uint32_t window_duration_us;
    uint32_t raw_edge_count;
    uint32_t logical_pulse_count;
    uint32_t overflow_total;
    float raw_edge_frequency_hz;
    float logical_frequency_hz;
    bool valid;
    bool fresh;
    bool overflow;
};
}

static_assert(sizeof(PulseCounterApi::Window) >= 64, "PulseCounterApi::Window layout changed");

/// @brief Interface for counting pulses with an interrupt-backed, atomic
/// task-level window snapshot.
class PulseCounter {
public:
    /// @brief Set up pulse counting on both edges.
    /// Raw edges are preserved; rising edges are reported as logical pulses.
    /// @param pin The pin to count pulses on.
    /// @param nominal_window_ms Expected task-level sample-window duration.
    /// @return false if there was an error setting up the pulse counter.
    bool begin(int pin, uint32_t nominal_window_ms = 100);

    /// @brief Atomically close the current window and begin the next one.
    /// @param window_end_us Monotonic timestamp at the end of the window.
    /// @return Raw and logical counts, timing, frequencies, and quality.
    PulseCounterApi::Window snapshot(uint64_t window_end_us);

private:
    static void pinChangeIsr(void* context);
    void onPinChange();

    int _pin = -1;
    int _interrupt_pin = -1;
    uint32_t _nominal_window_us = 100000;
    bool _initialized = false;
    portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

    uint64_t _window_start_us = 0;
    uint64_t _first_edge_us = 0;
    uint64_t _last_edge_us = 0;
    uint32_t _raw_edge_count = 0;
    uint32_t _logical_pulse_count = 0;
    uint32_t _overflow_total = 0;
    bool _overflow = false;
};
