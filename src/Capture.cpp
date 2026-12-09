#include "Capture.h"

#include <Arduino.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>

#include <cstring>

namespace Capture {

static_assert(sizeof(float) == 4, "Capture requires IEEE-754 32-bit float");
static_assert(sizeof(uint32_t) == 4, "Capture requires 32-bit uint32_t");
static_assert(sizeof(uint64_t) == 8, "Capture requires 64-bit uint64_t");
static_assert(
    HEADER_SIZE == 4 + 4 + (2 * 2) + 4 + (2 * 8) + (4 * 4),
    "Capture header layout changed");
static_assert(
    PAYLOAD_SIZE ==
        (14 * 8) + (7 * 4) + 4 + (12 * 4) + (2 * 2) + (6 * 4) +
        (8 * 4) + 4 + (2 * 2) + 4 + 8 + (6 * 4) +
        (4 * 4) + 1 + 3,   // schema v3: 4 floats + phase u8 + 3 pad
    "Capture payload layout changed");
static_assert(FRAME_SIZE == 364, "Capture frame size changed");
static_assert(RING_CAPACITY == 8, "Telemetry ring capacity changed");
static_assert(sizeof(LatestStatus) == 20, "Capture latest-status layout changed");

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static Frame s_ring[RING_CAPACITY] = {};
static size_t s_head = 0;
static size_t s_tail = 0;
static size_t s_count = 0;
static bool s_frame_reserved = false;
static bool s_has_latest = false;
static LatestStatus s_latest_status = {};

static Event s_events[4] = {};
static size_t s_event_head = 0;
static size_t s_event_tail = 0;
static size_t s_event_count = 0;

static uint64_t s_boot_id = 0;
static uint32_t s_capture_sequence = 0;
static uint32_t s_producer_overrun_total = 0;
static uint32_t s_network_drop_total = 0;
static CaptureStatus s_capture = {};

static uint64_t makeId() {
    uint64_t value = (static_cast<uint64_t>(esp_random()) << 32) | esp_random();
    return value == 0 ? 1 : value;
}

static void pushEventLocked(EventType type, CaptureStopReason reason, uint64_t timestamp_us) {
    Event event = {
        .type = type,
        .reason = reason,
        .timestamp_us = timestamp_us,
        .run_id = s_capture.run_id,
        .capture_sequence = s_capture.last_sequence,
        .state_revision = s_capture.state_revision,
    };

    if (s_event_count == (sizeof(s_events) / sizeof(s_events[0]))) {
        s_event_tail = (s_event_tail + 1) % (sizeof(s_events) / sizeof(s_events[0]));
        s_event_count--;
        s_network_drop_total++;
    }
    s_events[s_event_head] = event;
    s_event_head = (s_event_head + 1) % (sizeof(s_events) / sizeof(s_events[0]));
    s_event_count++;
}

void initialize() {
    portENTER_CRITICAL(&s_mux);
    s_head = 0;
    s_tail = 0;
    s_count = 0;
    s_frame_reserved = false;
    s_event_head = 0;
    s_event_tail = 0;
    s_event_count = 0;
    s_has_latest = false;
    s_latest_status = {};
    s_capture_sequence = 0;
    s_producer_overrun_total = 0;
    s_network_drop_total = 0;
    s_capture = {};
    s_boot_id = makeId();
    portEXIT_CRITICAL(&s_mux);
}

uint64_t bootId() {
    portENTER_CRITICAL(&s_mux);
    const uint64_t value = s_boot_id;
    portEXIT_CRITICAL(&s_mux);
    return value;
}

Frame* reserveFrame() {
    portENTER_CRITICAL(&s_mux);
    if (s_frame_reserved) {
        s_producer_overrun_total++;
        portEXIT_CRITICAL(&s_mux);
        return nullptr;
    }

    s_frame_reserved = true;
    Frame& frame = s_ring[s_head];
    if (s_count == RING_CAPACITY) {
        s_tail = (s_tail + 1) % RING_CAPACITY;
        s_count--;
        s_producer_overrun_total++;
    }
    portEXIT_CRITICAL(&s_mux);

    frame = {};
    return &frame;
}

bool commitFrame(Frame* frame) {
    portENTER_CRITICAL(&s_mux);
    if (!s_frame_reserved || frame != &s_ring[s_head]) {
        portEXIT_CRITICAL(&s_mux);
        return false;
    }

    const uint64_t now_us = frame->sampler_timestamp_us;
    frame->boot_id = s_boot_id;
    frame->capture_sequence = ++s_capture_sequence;

    if (s_capture.phase == CapturePhase::Active ||
        s_capture.phase == CapturePhase::Stopping) {
        frame->run_id = s_capture.run_id;
        frame->flags |= CaptureActive;
        s_capture.last_sequence = frame->capture_sequence;

        CaptureStopReason reason = CaptureStopReason::None;
        if (s_capture.phase == CapturePhase::Stopping) {
            reason = CaptureStopReason::Requested;
        } else if (now_us >= s_capture.deadline_us) {
            reason = CaptureStopReason::Deadline;
        }

        if (reason != CaptureStopReason::None) {
            frame->flags |= CaptureFinal;
            s_capture.phase = CapturePhase::Completed;
            s_capture.stop_reason = reason;
            s_capture.stopped_us = now_us;
            s_capture.state_revision++;
            pushEventLocked(EventType::CaptureStopped, reason, now_us);
        }
    } else {
        frame->run_id = 0;
    }

    frame->capture_overrun_total = s_producer_overrun_total;
    frame->network_drop_total = s_network_drop_total;
    frame->state_revision = s_capture.state_revision;

    s_head = (s_head + 1) % RING_CAPACITY;
    s_count++;
    s_latest_status = {
        .flags = frame->flags,
        .acquisition_sequence = frame->acquisition_sequence,
        .capture_sequence = frame->capture_sequence,
        .missed_sampler_ticks = frame->missed_sampler_ticks,
        .control_overrun_total = frame->control_overrun_total,
    };
    s_has_latest = true;
    s_frame_reserved = false;

    portEXIT_CRITICAL(&s_mux);
    return true;
}

void publishFrame(const Frame& source) {
    Frame* frame = reserveFrame();
    if (frame == nullptr) {
        return;
    }
    *frame = source;
    commitFrame(frame);
}

bool popFrame(Frame& frame) {
    portENTER_CRITICAL(&s_mux);
    if (s_count == 0) {
        portEXIT_CRITICAL(&s_mux);
        return false;
    }
    frame = s_ring[s_tail];
    s_tail = (s_tail + 1) % RING_CAPACITY;
    s_count--;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

LatestStatus getLatestStatus() {
    portENTER_CRITICAL(&s_mux);
    LatestStatus status = s_latest_status;
    const bool available = s_has_latest;
    if (!available) {
        status = {};
    }
    portEXIT_CRITICAL(&s_mux);
    return status;
}

bool startRecording(uint32_t maximum_duration_ms, CaptureStatus& status) {
    if (maximum_duration_ms == 0) {
        return false;
    }

    const uint64_t now_us = esp_timer_get_time();
    const uint64_t run_id = makeId();
    portENTER_CRITICAL(&s_mux);
    if (s_capture.phase == CapturePhase::Active ||
        s_capture.phase == CapturePhase::Stopping) {
        status = s_capture;
        portEXIT_CRITICAL(&s_mux);
        return false;
    }

    const uint32_t next_revision = s_capture.state_revision + 1;
    s_capture = {
        .phase = CapturePhase::Active,
        .stop_reason = CaptureStopReason::None,
        .run_id = run_id,
        .started_us = now_us,
        .deadline_us = now_us + (static_cast<uint64_t>(maximum_duration_ms) * 1000ULL),
        .stopped_us = 0,
        .start_sequence = s_capture_sequence + 1,
        .last_sequence = 0,
        .state_revision = next_revision,
        .capture_overrun_at_start = s_producer_overrun_total,
        .network_drop_at_start = s_network_drop_total,
    };
    pushEventLocked(EventType::CaptureStarted, CaptureStopReason::None, now_us);
    status = s_capture;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

bool stopRecording(uint64_t run_id, CaptureStatus& status) {
    portENTER_CRITICAL(&s_mux);
    if (s_capture.run_id != run_id || run_id == 0) {
        status = s_capture;
        portEXIT_CRITICAL(&s_mux);
        return false;
    }

    if (s_capture.phase == CapturePhase::Active) {
        s_capture.phase = CapturePhase::Stopping;
        s_capture.state_revision++;
    }
    status = s_capture;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

CaptureStatus getCaptureStatus() {
    portENTER_CRITICAL(&s_mux);
    const CaptureStatus status = s_capture;
    portEXIT_CRITICAL(&s_mux);
    return status;
}

bool popEvent(Event& event) {
    portENTER_CRITICAL(&s_mux);
    if (s_event_count == 0) {
        portEXIT_CRITICAL(&s_mux);
        return false;
    }
    event = s_events[s_event_tail];
    s_event_tail = (s_event_tail + 1) % (sizeof(s_events) / sizeof(s_events[0]));
    s_event_count--;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

void noteNetworkDrop(uint32_t count) {
    portENTER_CRITICAL(&s_mux);
    s_network_drop_total += count;
    portEXIT_CRITICAL(&s_mux);
}

uint32_t networkDropTotal() {
    portENTER_CRITICAL(&s_mux);
    const uint32_t value = s_network_drop_total;
    portEXIT_CRITICAL(&s_mux);
    return value;
}

uint32_t producerOverrunTotal() {
    portENTER_CRITICAL(&s_mux);
    const uint32_t value = s_producer_overrun_total;
    portEXIT_CRITICAL(&s_mux);
    return value;
}

uint32_t currentSequence() {
    portENTER_CRITICAL(&s_mux);
    const uint32_t value = s_capture_sequence;
    portEXIT_CRITICAL(&s_mux);
    return value;
}

uint32_t oldestSequence() {
    portENTER_CRITICAL(&s_mux);
    const uint32_t value =
        s_count > 0 ? s_ring[s_tail].capture_sequence : s_capture_sequence + 1;
    portEXIT_CRITICAL(&s_mux);
    return value;
}

void noteStateChange() {
    portENTER_CRITICAL(&s_mux);
    s_capture.state_revision++;
    portEXIT_CRITICAL(&s_mux);
}

uint32_t crc32(const uint8_t* data, size_t size) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            const uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

class WireWriter {
public:
    WireWriter(uint8_t* output, size_t size) : _output(output), _size(size) {}

    void bytes(const uint8_t* value, size_t size) {
        if (_offset + size > _size) {
            _valid = false;
            return;
        }
        memcpy(_output + _offset, value, size);
        _offset += size;
    }

    void u8(uint8_t value) {
        bytes(&value, sizeof(value));
    }

    void u16(uint16_t value) {
        uint8_t encoded[2] = {
            static_cast<uint8_t>(value),
            static_cast<uint8_t>(value >> 8),
        };
        bytes(encoded, sizeof(encoded));
    }

    void u32(uint32_t value) {
        uint8_t encoded[4] = {
            static_cast<uint8_t>(value),
            static_cast<uint8_t>(value >> 8),
            static_cast<uint8_t>(value >> 16),
            static_cast<uint8_t>(value >> 24),
        };
        bytes(encoded, sizeof(encoded));
    }

    void i32(int32_t value) {
        u32(static_cast<uint32_t>(value));
    }

    void u64(uint64_t value) {
        u32(static_cast<uint32_t>(value));
        u32(static_cast<uint32_t>(value >> 32));
    }

    void f32(float value) {
        uint32_t encoded = 0;
        memcpy(&encoded, &value, sizeof(encoded));
        u32(encoded);
    }

    bool validAt(size_t expected) const {
        return _valid && _offset == expected;
    }

private:
    uint8_t* _output;
    size_t _size;
    size_t _offset = 0;
    bool _valid = true;
};

bool encodeFrame(const Frame& frame, uint8_t* output, size_t output_size) {
    if (output == nullptr || output_size < FRAME_SIZE) {
        return false;
    }

    memset(output, 0, FRAME_SIZE);
    WireWriter writer(output, FRAME_SIZE);
    static const uint8_t magic[4] = {'L', 'U', 'P', 'A'};
    writer.bytes(magic, sizeof(magic));
    writer.u8(API_VERSION);
    writer.u8(SCHEMA_VERSION);
    writer.u8(FRAME_TYPE_SAMPLE);
    writer.u8(HEADER_SIZE);
    writer.u16(FRAME_SIZE);
    writer.u16(PAYLOAD_SIZE);
    writer.u32(frame.flags);
    writer.u64(frame.boot_id);
    writer.u64(frame.run_id);
    writer.u32(frame.acquisition_sequence);
    writer.u32(frame.capture_sequence);
    writer.u32(0);
    writer.u32(0);

    writer.u64(frame.sampler_timestamp_us);
    writer.u64(frame.pressure_timestamp_us);
    writer.u64(frame.rtd1_timestamp_us);
    writer.u64(frame.rtd2_timestamp_us);
    writer.u64(frame.control_timestamp_us);
    writer.u64(frame.actuator_timestamp_us);
    writer.u64(frame.flow1_window_start_us);
    writer.u64(frame.flow1_window_end_us);
    writer.u64(frame.flow1_first_edge_us);
    writer.u64(frame.flow1_last_edge_us);
    writer.u64(frame.flow2_window_start_us);
    writer.u64(frame.flow2_window_end_us);
    writer.u64(frame.flow2_first_edge_us);
    writer.u64(frame.flow2_last_edge_us);

    writer.u32(frame.acquisition_dt_us);
    writer.u32(frame.control_dt_us);
    writer.u32(frame.control_execution_us);
    writer.u32(frame.missed_sampler_ticks);
    writer.u32(frame.control_overrun_total);
    writer.u32(frame.capture_overrun_total);
    writer.u32(frame.network_drop_total);
    writer.i32(frame.pressure_raw_counts);

    writer.f32(frame.pressure_raw_absolute_bar);
    writer.f32(frame.pressure_filtered_bar);
    writer.f32(frame.flow1_raw_edge_frequency_hz);
    writer.f32(frame.flow1_logical_frequency_hz);
    writer.f32(frame.flow1_calibrated_ml_s);
    writer.f32(frame.flow1_total_ml);
    writer.f32(frame.flow2_raw_edge_frequency_hz);
    writer.f32(frame.flow2_logical_frequency_hz);
    writer.f32(frame.flow2_calibrated_ml_s);
    writer.f32(frame.flow2_total_ml);
    writer.f32(frame.net_flow_ml_s);
    writer.f32(frame.total_flow_volume_ml);

    writer.u16(frame.rtd1_raw_code);
    writer.u16(frame.rtd2_raw_code);
    writer.u32(frame.flow1_raw_edge_count);
    writer.u32(frame.flow1_logical_pulse_count);
    writer.u32(frame.flow1_window_duration_us);
    writer.u32(frame.flow2_raw_edge_count);
    writer.u32(frame.flow2_logical_pulse_count);
    writer.u32(frame.flow2_window_duration_us);

    writer.f32(frame.rtd1_raw_temperature_c);
    writer.f32(frame.rtd1_filtered_temperature_c);
    writer.f32(frame.rtd2_raw_temperature_c);
    writer.f32(frame.rtd2_filtered_temperature_c);
    writer.f32(frame.pump_requested_fraction);
    writer.f32(frame.pump_applied_fraction);
    writer.f32(frame.heater_requested_fraction);
    writer.f32(frame.brew_setpoint);

    writer.u8(frame.machine_state);
    writer.u8(frame.fault_state);
    writer.u8(frame.brew_profile);
    writer.u8(frame.pump_delivery_quality);
    writer.u16(frame.interlock_flags);
    writer.u16(frame.output_flags);

    writer.u32(frame.heater_window_id);
    writer.u64(frame.heater_window_start_us);
    writer.u32(frame.heater_scheduled_on_us);
    writer.u32(frame.heater_period_us);
    writer.u32(frame.control_sequence);
    writer.u32(frame.flow1_overflow_total);
    writer.u32(frame.flow2_overflow_total);
    writer.u32(frame.state_revision);

    // --- schema v3: adaptive controller internals ---
    writer.f32(frame.brew_command);
    writer.f32(frame.feasible_ref_bar);
    writer.f32(frame.compliance_est);
    writer.f32(frame.conductance_est);
    writer.u8(frame.brew_phase);
    writer.u8(frame.brew_submode);
    writer.u8(0);
    writer.u8(0);

    if (!writer.validAt(FRAME_SIZE)) {
        return false;
    }

    const uint32_t payload_crc = crc32(output + HEADER_SIZE, PAYLOAD_SIZE);
    output[40] = static_cast<uint8_t>(payload_crc);
    output[41] = static_cast<uint8_t>(payload_crc >> 8);
    output[42] = static_cast<uint8_t>(payload_crc >> 16);
    output[43] = static_cast<uint8_t>(payload_crc >> 24);
    return true;
}

namespace Shot {

static uint8_t s_wire[SHOT_WIRE_SIZE] = {};
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_capturing = false;
static bool s_frozen = false;
static uint16_t s_count = 0;
static uint32_t s_shot_id = 0;
static uint8_t s_brew_profile = 0;
static float s_brew_target = 0.0f;
static uint64_t s_start_us = 0;
static uint16_t s_decim = 1;
static uint32_t s_in_count = 0;

static inline int16_t quantize(float value, float scale) {
    const float scaled = value * scale;
    if (scaled > 32767.0f) return 32767;
    if (scaled < -32768.0f) return -32768;
    return static_cast<int16_t>(scaled < 0 ? scaled - 0.5f : scaled + 0.5f);
}

static inline void put16(size_t offset, int16_t value) {
    s_wire[offset] = static_cast<uint8_t>(value);
    s_wire[offset + 1] = static_cast<uint8_t>(static_cast<uint16_t>(value) >> 8);
}

static inline void put32(size_t offset, uint32_t value) {
    s_wire[offset] = static_cast<uint8_t>(value);
    s_wire[offset + 1] = static_cast<uint8_t>(value >> 8);
    s_wire[offset + 2] = static_cast<uint8_t>(value >> 16);
    s_wire[offset + 3] = static_cast<uint8_t>(value >> 24);
}

static inline void put64(size_t offset, uint64_t value) {
    put32(offset, static_cast<uint32_t>(value));
    put32(offset + 4, static_cast<uint32_t>(value >> 32));
}

static inline void putFloat(size_t offset, float value) {
    uint32_t encoded = 0;
    memcpy(&encoded, &value, sizeof(encoded));
    put32(offset, encoded);
}

static void writeHeader(uint64_t end_us, uint32_t preinfuse_ms,
                        float peak_pressure_bar, float final_volume_ml,
                        uint8_t final_phase, ShotAbortReason reason) {
    s_wire[0] = 'L'; s_wire[1] = 'S'; s_wire[2] = 'N'; s_wire[3] = 'P';
    s_wire[4] = SHOT_SNAPSHOT_VERSION;
    s_wire[5] = SHOT_CHANNELS;
    put16(6, static_cast<int16_t>(s_count));
    put16(8, static_cast<int16_t>(100u * s_decim));
    s_wire[10] = s_brew_profile;
    s_wire[11] = final_phase;
    s_wire[12] = static_cast<uint8_t>(reason);
    s_wire[13] = 0;
    put16(14, 0);
    put32(16, s_shot_id);
    put64(20, s_start_us);
    put64(28, end_us);
    putFloat(36, s_brew_target);
    putFloat(40, peak_pressure_bar);
    putFloat(44, final_volume_ml);
    put32(48, preinfuse_ms);
    for (size_t i = 52; i < SHOT_HEADER_SIZE; ++i) s_wire[i] = 0;
}

} // namespace Shot

void beginShot(uint32_t shot_id, uint8_t brew_profile, float brew_target_bar, uint64_t start_us) {
    portENTER_CRITICAL(&Shot::s_mux);
    Shot::s_capturing = true;
    Shot::s_frozen = false;
    Shot::s_count = 0;
    Shot::s_decim = 1;
    Shot::s_in_count = 0;
    Shot::s_shot_id = shot_id;
    Shot::s_brew_profile = brew_profile;
    Shot::s_brew_target = brew_target_bar;
    Shot::s_start_us = start_us;
    portEXIT_CRITICAL(&Shot::s_mux);
}

void addShotSample(const ShotSample& sample) {
    if (!Shot::s_capturing) return;

    const uint32_t index = Shot::s_in_count++;
    if ((index % Shot::s_decim) != 0) return;

    if (Shot::s_count >= SHOT_CAPACITY) {
        const size_t stride = static_cast<size_t>(SHOT_CHANNELS) * 2;
        for (uint16_t i = 0; i < SHOT_CAPACITY / 2; ++i) {
            memcpy(&Shot::s_wire[SHOT_HEADER_SIZE + i * stride],
                   &Shot::s_wire[SHOT_HEADER_SIZE + (2 * i) * stride], stride);
        }
        Shot::s_count = SHOT_CAPACITY / 2;
        Shot::s_decim *= 2;
    }

    const size_t base = SHOT_HEADER_SIZE + static_cast<size_t>(Shot::s_count) * SHOT_CHANNELS * 2;
    Shot::put16(base + 0, Shot::quantize(sample.command_bar, 1000.0f));
    Shot::put16(base + 2, Shot::quantize(sample.pressure_bar, 1000.0f));
    Shot::put16(base + 4, Shot::quantize(sample.feasible_ref_bar, 1000.0f));
    Shot::put16(base + 6, Shot::quantize(sample.compliance, 1000.0f));
    Shot::put16(base + 8, Shot::quantize(sample.conductance, 1000.0f));
    Shot::put16(base + 10, Shot::quantize(sample.duty, 10000.0f));
    Shot::put16(base + 12, Shot::quantize(sample.flow1_ml_s, 1000.0f));
    Shot::put16(base + 14, Shot::quantize(sample.integrator_ml_s, 1000.0f));
    Shot::put16(base + 16, Shot::quantize(sample.feed_forward_ml_s, 1000.0f));
    Shot::put16(base + 18, Shot::quantize(sample.flow2_ml_s, 1000.0f));
    Shot::put16(base + 20, Shot::quantize(static_cast<float>(sample.condition_code), 1.0f));
    Shot::s_count++;
}

void freezeShot(uint64_t end_us, uint32_t preinfuse_ms, float peak_pressure_bar,
                float final_volume_ml, uint8_t final_phase, ShotAbortReason reason) {
    portENTER_CRITICAL(&Shot::s_mux);
    Shot::writeHeader(end_us, preinfuse_ms, peak_pressure_bar, final_volume_ml,
                      final_phase, reason);
    Shot::s_capturing = false;
    Shot::s_frozen = true;
    portEXIT_CRITICAL(&Shot::s_mux);
}

bool hasShotSnapshot() {
    return Shot::s_frozen;
}

uint32_t lastShotId() {
    return Shot::s_frozen ? Shot::s_shot_id : 0;
}

const uint8_t* getShotWire(size_t& length_out) {
    if (!Shot::s_frozen) {
        length_out = 0;
        return nullptr;
    }
    length_out = SHOT_HEADER_SIZE + static_cast<size_t>(Shot::s_count) * SHOT_CHANNELS * 2;
    return Shot::s_wire;
}

} // namespace Capture
