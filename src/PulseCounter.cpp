#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_timer.h>

#include "Debug.h"
#include "PulseCounter.h"

typedef void (*voidFuncPtrArg)(void*);

extern "C" {
    extern void __attachInterruptFunctionalArg(
        uint8_t pin,
        voidFuncPtrArg userFunc,
        void* arg,
        int intr_type,
        bool functional);
}

void IRAM_ATTR PulseCounter::pinChangeIsr(void* context) {
    reinterpret_cast<PulseCounter*>(context)->onPinChange();
}

void IRAM_ATTR PulseCounter::onPinChange() {
    const uint64_t timestamp_us = esp_timer_get_time();
    const bool rising_edge = gpio_get_level(static_cast<gpio_num_t>(_pin)) != 0;

    portENTER_CRITICAL_ISR(&_mux);
    if (_raw_edge_count == UINT32_MAX) {
        _overflow = true;
        _overflow_total++;
    } else {
        _raw_edge_count++;
    }

    if (rising_edge) {
        if (_logical_pulse_count == UINT32_MAX) {
            _overflow = true;
            _overflow_total++;
        } else {
            _logical_pulse_count++;
        }
    }

    if (_first_edge_us == 0) {
        _first_edge_us = timestamp_us;
    }
    _last_edge_us = timestamp_us;
    portEXIT_CRITICAL_ISR(&_mux);
}

bool PulseCounter::begin(int pin, uint32_t nominal_window_ms) {
    if (pin < 0 || nominal_window_ms == 0) {
        return false;
    }

    _pin = pin;
    _interrupt_pin = digitalPinToInterrupt(pin);
    _nominal_window_us = nominal_window_ms * 1000u;
    if (_interrupt_pin < 0) {
        Debug.printf("ERROR: Invalid pulse counter pin %d\n", pin);
        return false;
    }

    if (_initialized) {
        detachInterrupt(_interrupt_pin);
    }

    portENTER_CRITICAL(&_mux);
    _window_start_us = esp_timer_get_time();
    _first_edge_us = 0;
    _last_edge_us = 0;
    _raw_edge_count = 0;
    _logical_pulse_count = 0;
    _overflow = false;
    portEXIT_CRITICAL(&_mux);

    __attachInterruptFunctionalArg(
        _interrupt_pin,
        &PulseCounter::pinChangeIsr,
        this,
        CHANGE,
        false);
    _initialized = true;

    Debug.printf("Pulse counter initialized on interrupt %d\n", _interrupt_pin);
    return true;
}

PulseCounterApi::Window PulseCounter::snapshot(uint64_t window_end_us) {
    PulseCounterApi::Window window = {};

    portENTER_CRITICAL(&_mux);
    window.window_start_us = _window_start_us;
    window.window_end_us = window_end_us;
    window.first_edge_us = _first_edge_us;
    window.last_edge_us = _last_edge_us;
    window.raw_edge_count = _raw_edge_count;
    window.logical_pulse_count = _logical_pulse_count;
    window.overflow_total = _overflow_total;
    window.overflow = _overflow;

    _window_start_us = window_end_us;
    _first_edge_us = 0;
    _last_edge_us = 0;
    _raw_edge_count = 0;
    _logical_pulse_count = 0;
    _overflow = false;
    portEXIT_CRITICAL(&_mux);

    const uint64_t duration_us =
        window.window_end_us >= window.window_start_us
            ? window.window_end_us - window.window_start_us
            : 0;
    window.window_duration_us =
        duration_us > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(duration_us);
    window.valid = _initialized && duration_us > 0;
    window.fresh =
        window.valid && duration_us <= (static_cast<uint64_t>(_nominal_window_us) * 3u);

    if (window.valid) {
        const float frequency_scale = 1000000.0f / static_cast<float>(duration_us);
        window.raw_edge_frequency_hz =
            static_cast<float>(window.raw_edge_count) * frequency_scale;
        window.logical_frequency_hz =
            static_cast<float>(window.logical_pulse_count) * frequency_scale;
    }

    return window;
}
