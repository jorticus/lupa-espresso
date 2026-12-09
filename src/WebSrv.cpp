/**
 * Mongoose HTTP/WebSocket server.
 *
 * /ws for the dashboard (data/index.html).
 * /api/v1/control for agentic control.
 * /api/v1/capture reports fixed-size binary capture frames for agentic diagnosis.
 *
 * This has had a bit of a journey:
 * - Arduino WebServerAsync - too unstable, slow fetching HTML
 * - ESP-IDF httpd - uses heap allocations and was causing OOM, slow fetching HTML
 * - Mongoose - Fast! Memory efficient! No problems!
 */

#include "WebSrv.h"

#include "BrewControl.h"
#include "Data.h"
#include "Debug.h"
#include "HeatControl.h"
#include "IO.h"
#include "SensorSampler.h"
#include "StateMachine.h"
#include "StaticHeap.h"
#include "Task.h"
#include "config.h"
#include "hardware.h"
#if CONFIG_ENABLE_CONTROL_API
#include "Capture.h"
#include "IODiagnostics.h"
#endif

#include <esp_event.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <mongoose.h>

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>

#define MG_C_STR(a) {(char*)(a), sizeof(a) - 1}

// Mongoose's private pool (StaticHeap::calloc from system heap at boot). Each connection
// costs ~mg_connection + a small recv buffer (MG_IO_SIZE=512, see mongoose_config.h) + a
// grow-on-demand send buffer, so ~4 KB only fit ~2-3 connections.
//
// The pool is permanently reserved from the system heap, so its size must respect the
// board's real free-heap budget:
//  - V1 (ESP32-WROOM, this physical machine): the display sprite framebuffer is effectively
//    absent, leaving ~45 KB free heap (measured, MQTT+display up). A 12 KB pool (+8 KB fixed)
//    still leaves >30 KB free (well above the ~10 KB OTA reserve) and supports ~6 concurrent
//    websockets plus the 22 KB page serve.
//  - V2 (ESP32-S3, no PSRAM): allocates a ~57 KB 240x240x8 sprite framebuffer from DRAM, so
//    free heap is far lower AND this board cannot be tested yet. Keep the original minimal
//    4 KB pool to avoid an untestable RAM regression.
// Do not grow these unbounded.
#if !CONFIG_ENABLE_CONTROL_API || defined(CONFIG_IDF_TARGET_ESP32S3)
static constexpr size_t HEAP_SIZE = 4 * 1024;
#else
static constexpr size_t HEAP_SIZE = 12 * 1024;
#endif
static constexpr size_t CHUNK_SIZE = 512;
#if CONFIG_ENABLE_CONTROL_API
static constexpr size_t CONTROL_RESPONSE_SIZE = 1200;
static constexpr size_t REQUEST_ID_SIZE = 48;
static constexpr size_t COMMAND_SIZE = 48;
#endif

static StaticHeap heap(HEAP_SIZE);
static struct mg_mgr s_mgr;
static struct mg_connection* s_listener = nullptr;
#if CONFIG_ENABLE_CONTROL_API
static struct mg_connection* s_control_connection = nullptr;
static struct mg_connection* s_telemetry_connection = nullptr;
#endif
static TaskHandle_t s_mg_task = nullptr;
static volatile bool s_mg_running = false;
#if CONFIG_ENABLE_CONTROL_API
static bool s_telemetry_expected = false;
static uint64_t s_subscribed_run_id = 0;
#endif

#if CONFIG_ENABLE_CONTROL_API
extern const char* GEN_BUILD_VERSION;
#endif

extern "C" {

void* mg_calloc(std::size_t n, std::size_t size) {
    return heap.calloc(n, size);
}

void mg_free(void* ptr) {
    heap.free(ptr);
}

} // extern "C"

enum class ConnectionRole : uint8_t {
    Http = 0,
    Dashboard = 1,
#if CONFIG_ENABLE_CONTROL_API
    Control = 2,
    Capture = 3,
#endif
};

struct SensorPacket {
    uint8_t packet_type;
    float t1, t2, t3;
    float p1;
    float flow;
    float vol;
    float setpoint;
    float deviation;
    float effort;
    float conductance;
    float dP;
    uint8_t is_flowing;
    float pid_i, pid_d1, pid_d2;
    float t_sp;
    float b_pwr;
    uint8_t b_on;
    uint8_t state;
    uint8_t pull;
    uint8_t brew;
    uint32_t mem;
    // schema v3: cascade controller internals for the live dashboard
    float ref;        // feasible reference r (bar)
    float c_hat;      // online compliance estimate (mL/bar)
    float g_hat;      // online conductance estimate (mL/s/bar)
    float duty;       // applied pump duty [0,1]
    uint8_t phase;    // BrewControl::ShotPhase
    uint8_t submode;  // 0 = pressure, 1 = flow
} __attribute__((packed));

struct BrewStatsPacket {
    uint8_t packet_type;
    uint32_t start_brew_time;
    uint32_t end_brew_time;
    float preinfuse_volume;
    float total_volume;
    float avg_target_error;
    float avg_brew_pressure;
    int32_t brew_pressure_avg_count;
} __attribute__((packed));

struct MetadataPacket {
    uint8_t packet_type;
    char profileName[16];
} __attribute__((packed));

struct PidParamPacket {
    uint8_t packet_type;
    uint8_t pid_id;
    float sp;
    float p, i, d;
    float po;
} __attribute__((packed));

static_assert(sizeof(SensorPacket) == 74 + 18, "Dashboard SensorPacket ABI changed");
static_assert(sizeof(BrewStatsPacket) == 29, "Dashboard BrewStatsPacket ABI changed");
static_assert(sizeof(MetadataPacket) == 17, "Dashboard MetadataPacket ABI changed");
static_assert(sizeof(PidParamPacket) == 22, "Dashboard PidParamPacket ABI changed");

struct ConnState {
    const uint8_t* data;
    size_t len;
    size_t off;
};

#if CONFIG_ENABLE_CONTROL_API
struct RequestCacheEntry {
    bool used;
    uint32_t request_hash;
    uint32_t age;
    size_t response_length;
    char request_id[REQUEST_ID_SIZE + 1];
    char response[CONTROL_RESPONSE_SIZE];
};

static RequestCacheEntry s_request_cache[2] = {};
static uint32_t s_request_cache_age = 0;
static char s_control_response[CONTROL_RESPONSE_SIZE] = {};
static uint8_t s_wire_frame[Capture::FRAME_SIZE] = {};
#endif

static ConnectionRole getRole(const struct mg_connection* connection) {
    return static_cast<ConnectionRole>(
        static_cast<uint8_t>(connection->data[0]));
}

static void setRole(struct mg_connection* connection, ConnectionRole role) {
    connection->data[0] = static_cast<char>(role);
}

static bool commandEquals(const char* data, size_t length, const char* command) {
    const size_t command_length = strlen(command);
    return length == command_length &&
        memcmp(data, command, command_length) == 0;
}

static void packSensorPacket(SensorPacket& packet) {
    packet = {};
    packet.packet_type = 1;
    packet.t1 = SensorSampler::getHxTemperature();
    packet.t2 = SensorSampler::getBoilerTemperature();
    packet.t3 = SensorSampler::getEstimatedGroupheadTemperature();
    packet.p1 = SensorSampler::getPressure();
    packet.flow = SensorSampler::getFlowRate();
    packet.vol = SensorSampler::getTotalFlowVolume();
    packet.is_flowing = SensorSampler::isFlowing() ? 1 : 0;

    // Brew
    const auto metrics = BrewControl::getMetrics();
    const auto control = BrewControl::getControlObservation();
    packet.deviation = metrics.deviation;
    packet.effort = metrics.effort;
    packet.conductance = metrics.conductance;
    packet.setpoint = control.command;   // instantaneous tracked command (preinfusion/brew)
    packet.dP = metrics.dP;
    // Adaptive controller internals (live dashboard)
    packet.ref = control.feasible_ref;
    packet.c_hat = control.compliance;
    packet.g_hat = control.conductance;
    packet.duty = control.duty;
    packet.phase = control.phase;
    packet.submode = control.submode;

    // Boiler
    packet.pid_i = HeatControl::pid_i.last();
    packet.pid_d1 = HeatControl::pid_d.last();
    packet.pid_d2 = HeatControl::pid_d2.last();
    packet.t_sp = HeatControl::getSetpoint();
    packet.b_pwr = IO::getHeatPower() * CONFIG_BOILER_FULL_POWER_WATTS;
    packet.b_on = IO::isHeaterOn() ? 1 : 0;

    // State
    packet.state = static_cast<uint8_t>(State::getState());
    packet.pull = IO::isLeverPulled() ? 1 : 0;
    packet.brew = IO::isBrewing() ? 1 : 0;
    packet.mem = esp_get_free_heap_size();
}

static void packBrewStatsPacket(BrewStatsPacket& packet) {
    packet = {};
    packet.packet_type = 2;
    const auto stats = State::getSnapshot().brew_stats;
    packet.start_brew_time = stats.start_brew_time;
    packet.end_brew_time = stats.end_brew_time;
    packet.preinfuse_volume = stats.preinfuse_volume;
    packet.total_volume = stats.total_volume;
    packet.avg_target_error = BrewControl::getMetrics().deviation;
    packet.avg_brew_pressure = stats.avg_brew_pressure;
    packet.brew_pressure_avg_count = stats.brew_pressure_avg_count;
}

static void packMetadataPacket(MetadataPacket& packet) {
    packet = {};
    packet.packet_type = 3;
    const std::string profile = BrewControl::getProfileString();
    snprintf(packet.profileName, sizeof(packet.profileName), "%s", profile.c_str());
}

static void packPidParamPacket(PidParamPacket& packet, uint8_t id) {
    // TODO: Support one of two PID engines.
    packet = {};
    packet.packet_type = 4;
    packet.pid_id = id;
}

#if CONFIG_ENABLE_CONTROL_API
static bool copyJsonString(
    struct mg_str json,
    const char* path,
    char* output,
    size_t output_size) {
    int token_length = 0;
    const int offset = mg_json_get(json, path, &token_length);
    if (offset < 0 || token_length < 2 || json.buf[offset] != '"' ||
        static_cast<size_t>(token_length) > output_size) {
        return false;
    }
    return mg_json_unescape(
        mg_str_n(json.buf + offset + 1, static_cast<size_t>(token_length - 2)),
        output,
        output_size);
}

static bool copyJsonNumberToken(
    struct mg_str json,
    const char* path,
    char* output,
    size_t output_size) {
    int token_length = 0;
    const int offset = mg_json_get(json, path, &token_length);
    if (offset < 0 || token_length <= 0 ||
        static_cast<size_t>(token_length) >= output_size) {
        return false;
    }
    for (int i = 0; i < token_length; ++i) {
        const char value = json.buf[offset + i];
        if ((value < '0' || value > '9') && value != '-') {
            return false;
        }
    }
    memcpy(output, json.buf + offset, token_length);
    output[token_length] = '\0';
    return true;
}

static bool isSafeIdentifier(const char* value, size_t maximum_length) {
    const size_t length = strlen(value);
    if (length == 0 || length > maximum_length) {
        return false;
    }
    for (size_t i = 0; i < length; ++i) {
        const char character = value[i];
        const bool valid =
            (character >= 'a' && character <= 'z') ||
            (character >= 'A' && character <= 'Z') ||
            (character >= '0' && character <= '9') ||
            character == '-' || character == '_' || character == '.';
        if (!valid) {
            return false;
        }
    }
    return true;
}

static bool parseHexId(
    struct mg_str json,
    const char* path,
    uint64_t& value,
    bool required = true) {
    char text[24] = {};
    if (!copyJsonString(json, path, text, sizeof(text))) {
        value = 0;
        return !required;
    }
    char* end = nullptr;
    value = strtoull(text, &end, 16);
    return end != text && *end == '\0' && value != 0;
}

static bool parseUint32(
    struct mg_str json,
    const char* path,
    uint32_t& value) {
    char text[16] = {};
    if (!copyJsonNumberToken(json, path, text, sizeof(text)) ||
        text[0] == '-') {
        return false;
    }
    char* end = nullptr;
    const unsigned long parsed = strtoul(text, &end, 10);
    if (end == text || *end != '\0') {
        return false;
    }
    value = static_cast<uint32_t>(parsed);
    return static_cast<unsigned long>(value) == parsed;
}

static const char* capturePhaseName(Capture::CapturePhase phase) {
    switch (phase) {
        case Capture::CapturePhase::Idle: return "idle";
        case Capture::CapturePhase::Active: return "active";
        case Capture::CapturePhase::Stopping: return "stopping";
        case Capture::CapturePhase::Completed: return "completed";
    }
    return "unknown";
}

static const char* captureStopReasonName(Capture::CaptureStopReason reason) {
    switch (reason) {
        case Capture::CaptureStopReason::None: return "none";
        case Capture::CaptureStopReason::Requested: return "requested";
        case Capture::CaptureStopReason::Deadline: return "deadline";
    }
    return "unknown";
}

static RequestCacheEntry* findCachedRequest(const char* request_id) {
    for (auto& entry : s_request_cache) {
        if (entry.used && strcmp(entry.request_id, request_id) == 0) {
            return &entry;
        }
    }
    return nullptr;
}

static void sendControlText(
    struct mg_connection* connection,
    const char* response,
    size_t response_length) {
    if (connection->send.len > CONFIG_CAPTURE_SEND_BACKLOG_BYTES) {
        connection->is_closing = 1;
        return;
    }
    mg_ws_send(connection, response, response_length, WEBSOCKET_OP_TEXT);
}

static void cacheAndSend(
    struct mg_connection* connection,
    const char* request_id,
    uint32_t request_hash,
    const char* response) {
    const size_t response_length = strlen(response);
    RequestCacheEntry* target = nullptr;
    for (auto& entry : s_request_cache) {
        if (!entry.used) {
            target = &entry;
            break;
        }
        if (target == nullptr || entry.age < target->age) {
            target = &entry;
        }
    }

    if (target != nullptr && response_length < sizeof(target->response)) {
        target->used = true;
        target->request_hash = request_hash;
        target->age = ++s_request_cache_age;
        target->response_length = response_length;
        snprintf(target->request_id, sizeof(target->request_id), "%s", request_id);
        memcpy(target->response, response, response_length + 1);
    }
    sendControlText(connection, response, response_length);
}

static void formatErrorResponse(
    const char* request_id,
    const char* code,
    const char* message) {
    snprintf(
        s_control_response,
        sizeof(s_control_response),
        "{\"api_version\":1,\"request_id\":\"%s\",\"accepted\":false,"
        "\"code\":\"%s\",\"message\":\"%s\",\"boot_id\":\"%016llx\","
        "\"state_revision\":%u,\"result\":{}}",
        request_id,
        code,
        message,
        static_cast<unsigned long long>(Capture::bootId()),
        Capture::getCaptureStatus().state_revision);
}

static void checkControlFormat(int length, const char* request_id) {
    if (length < 0 ||
        static_cast<size_t>(length) >= sizeof(s_control_response)) {
        formatErrorResponse(
            request_id,
            "internal_error",
            "response formatting exceeded firmware bounds");
    }
}




static void formatStatusResponse(const char* request_id) {
    const Capture::CaptureStatus capture = Capture::getCaptureStatus();
    Capture::LatestStatus latest = Capture::getLatestStatus();
    const bool has_frame =
        latest.acquisition_sequence != 0 || latest.capture_sequence != 0;
    const IO::OutputSnapshot outputs = IO::getOutputSnapshot();
    const IO::InterlockSnapshot interlocks = IO::getInterlockSnapshot();
    const State::MachineState machine_state = State::getState();
    const State::FaultState fault_state = State::getSnapshot().fault_state;

    const int length = snprintf(
        s_control_response,
        sizeof(s_control_response),
        "{\"api_version\":1,\"request_id\":\"%s\",\"accepted\":true,"
        "\"code\":\"ok\",\"message\":\"\",\"boot_id\":\"%016llx\","
        "\"state_revision\":%u,\"result\":{"
        "\"machine_state\":{\"code\":%u,\"name\":\"%s\"},"
        "\"fault_state\":{\"code\":%u,\"name\":\"%s\"},"
        "\"capture\":{\"phase\":\"%s\",\"run_id\":\"%016llx\","
        "\"started_us\":%llu,\"deadline_us\":%llu,\"stopped_us\":%llu,"
        "\"start_sequence\":%u,\"last_sequence\":%u,\"stop_reason\":\"%s\"},"
        "\"sensors\":{\"frame_available\":%s,\"flags\":%u,"
        "\"acquisition_sequence\":%u,\"capture_sequence\":%u},"
        "\"interlocks\":{\"reservoir_low\":%s,\"boiler_low\":%s,"
        "\"boiler_low_available\":%s,\"lever_pulled\":%s},"
        "\"outputs\":{\"pump_requested\":%.6g,\"pump_applied\":%.6g,"
        "\"heater_requested\":%.6g,\"heater_on\":%s,"
        "\"fill_solenoid\":%s,\"delivery_quality\":\"gate_command_only\"},"
        "\"counters\":{\"sampler_missed\":%u,\"control_overrun\":%u,"
        "\"capture_overrun\":%u,\"network_drop\":%u}}}",
        request_id,
        static_cast<unsigned long long>(Capture::bootId()),
        capture.state_revision,
        static_cast<unsigned>(machine_state),
        State::toString(machine_state),
        static_cast<unsigned>(fault_state),
        State::toString(fault_state),
        capturePhaseName(capture.phase),
        static_cast<unsigned long long>(capture.run_id),
        static_cast<unsigned long long>(capture.started_us),
        static_cast<unsigned long long>(capture.deadline_us),
        static_cast<unsigned long long>(capture.stopped_us),
        capture.start_sequence,
        capture.last_sequence,
        captureStopReasonName(capture.stop_reason),
        has_frame ? "true" : "false",
        latest.flags,
        latest.acquisition_sequence,
        latest.capture_sequence,
        interlocks.reservoir_low_effective ? "true" : "false",
        interlocks.boiler_low_effective ? "true" : "false",
        interlocks.boiler_low_available ? "true" : "false",
        interlocks.lever_pulled ? "true" : "false",
        outputs.pump_requested_fraction,
        outputs.pump_applied_fraction,
        outputs.heater_requested_fraction,
        outputs.heater_pin_active ? "true" : "false",
        outputs.fill_solenoid_applied ? "true" : "false",
        latest.missed_sampler_ticks,
        latest.control_overrun_total,
        Capture::producerOverrunTotal(),
        Capture::networkDropTotal());
    checkControlFormat(length, request_id);
}

static void handleControlMessage(
    struct mg_connection* connection,
    struct mg_str json) {
    const uint64_t receive_timestamp_us = esp_timer_get_time();
    char request_id[REQUEST_ID_SIZE + 1] = {};
    char command[COMMAND_SIZE + 1] = {};

    if (mg_json_get_long(json, "$.api_version", -1) != Capture::API_VERSION ||
        !copyJsonString(json, "$.request_id", request_id, sizeof(request_id)) ||
        !copyJsonString(json, "$.command", command, sizeof(command)) ||
        !isSafeIdentifier(request_id, REQUEST_ID_SIZE)) {
        formatErrorResponse("", "invalid_argument", "invalid request envelope");
        sendControlText(connection, s_control_response, strlen(s_control_response));
        return;
    }

    const uint32_t request_hash = Capture::crc32(
        reinterpret_cast<const uint8_t*>(json.buf),
        json.len);
    RequestCacheEntry* cached = findCachedRequest(request_id);
    if (cached != nullptr) {
        if (cached->request_hash == request_hash) {
            cached->age = ++s_request_cache_age;
            sendControlText(connection, cached->response, cached->response_length);
        } else {
            formatErrorResponse(
                request_id,
                "request_id_conflict",
                "request id was reused with different content");
            sendControlText(connection, s_control_response, strlen(s_control_response));
        }
        return;
    }

    if (strcmp(command, "capabilities.get") == 0) {
#if defined(LUPA_V2)
        static const char* board = "lupa-v2";
        static const char* boiler_low_available = "false";
#else
        static const char* board = "lupa-v1";
        static const char* boiler_low_available = "true";
#endif
        static const char* capture_api_available = "true";
        const uint64_t boot_id = Capture::bootId();
        const uint32_t revision = Capture::getCaptureStatus().state_revision;
        const int length = snprintf(
            s_control_response,
            sizeof(s_control_response),
            "{\"api_version\":1,\"request_id\":\"%s\",\"accepted\":true,"
            "\"code\":\"ok\",\"message\":\"\",\"boot_id\":\"%016llx\","
            "\"state_revision\":%u,\"result\":{"
            "\"firmware_version\":\"%s\",\"board\":\"%s\","
            "\"capture\":{\"schema_version\":3,\"frame_size\":%u,"
            "\"endian\":\"little\",\"magic\":\"LUPA\",\"nominal_rate_hz\":10,"
            "\"ring_capacity\":%u,\"crc\":\"crc32_ieee_payload\"},"
            "\"channels\":{\"pressure\":true,\"rtd1_hx\":true,"
            "\"rtd2_steam_boiler\":true,\"flow1\":true,\"flow2\":true,"
            "\"boiler_low_available\":%s},"
            "\"active_levels\":{\"lever_pulled\":\"high\","
            "\"reservoir_low_effective\":\"low_active_field_verified\","
            "\"boiler_low\":\"touch_v1_unavailable_v2\"},"
            "\"pressure\":{\"convention\":\"sensor_scaled_absolute_unverified\","
            "\"calibrated_gauge_available\":false},"
            "\"actuation_delivery_quality\":\"gate_command_only\","
            "\"capture\":{\"available\":%s,\"minimum_duration_ms\":%u,"
            "\"maximum_duration_ms\":%u},"
            "\"commands\":{\"capabilities.get\":true,\"status.get\":true,"
            "\"clock.ping\":true,\"capture.start\":%s,\"capture.stop\":%s,"
            "\"capture.status\":%s,\"capture.subscribe\":%s,"
            "\"shot.status\":%s,\"shot.snapshot\":%s}}}",
            request_id,
            static_cast<unsigned long long>(boot_id),
            revision,
            GEN_BUILD_VERSION,
            board,
            static_cast<unsigned>(Capture::FRAME_SIZE),
            static_cast<unsigned>(Capture::RING_CAPACITY),
            boiler_low_available,
            capture_api_available,
            CONFIG_CAPTURE_MIN_DURATION_MS,
            CONFIG_CAPTURE_MAX_DURATION_MS,
            capture_api_available,
            capture_api_available,
            capture_api_available,
            capture_api_available,
            capture_api_available,
            capture_api_available);
        checkControlFormat(length, request_id);
    } else if (
        strcmp(command, "status.get") == 0 ||
        strcmp(command, "capture.status") == 0) {
        formatStatusResponse(request_id);
    } else if (strcmp(command, "clock.ping") == 0) {
        char host_token[32] = "0";
        copyJsonNumberToken(
            json,
            "$.arguments.host_monotonic_ns",
            host_token,
            sizeof(host_token));
        const uint64_t send_timestamp_us = esp_timer_get_time();
        snprintf(
            s_control_response,
            sizeof(s_control_response),
            "{\"api_version\":1,\"request_id\":\"%s\",\"accepted\":true,"
            "\"code\":\"ok\",\"message\":\"\",\"boot_id\":\"%016llx\","
            "\"state_revision\":%u,\"result\":{\"host_monotonic_ns\":%s,"
            "\"firmware_receive_us\":%llu,\"firmware_send_us\":%llu}}",
            request_id,
            static_cast<unsigned long long>(Capture::bootId()),
            Capture::getCaptureStatus().state_revision,
            host_token,
            static_cast<unsigned long long>(receive_timestamp_us),
            static_cast<unsigned long long>(send_timestamp_us));
    } else if (strcmp(command, "capture.start") == 0) {
        const long duration_ms = mg_json_get_long(
            json,
            "$.arguments.maximum_duration_ms",
            -1);
        if (duration_ms < CONFIG_CAPTURE_MIN_DURATION_MS ||
            duration_ms > CONFIG_CAPTURE_MAX_DURATION_MS) {
            formatErrorResponse(
                request_id,
                "invalid_argument",
                "maximum_duration_ms is outside firmware bounds");
        } else {
            Capture::CaptureStatus capture = {};
            if (!Capture::startRecording(
                    static_cast<uint32_t>(duration_ms),
                    capture)) {
                formatErrorResponse(request_id, "busy", "a capture is already active");
            } else {
                s_telemetry_expected = true;
                snprintf(
                    s_control_response,
                    sizeof(s_control_response),
                    "{\"api_version\":1,\"request_id\":\"%s\","
                    "\"accepted\":true,\"code\":\"ok\",\"message\":\"\","
                    "\"boot_id\":\"%016llx\",\"state_revision\":%u,"
                    "\"result\":{\"run_id\":\"%016llx\",\"phase\":\"active\","
                    "\"start_sequence\":%u,\"started_us\":%llu,"
                    "\"stop_deadline_us\":%llu,\"effective_rate_hz\":10,"
                    "\"schema_version\":3,\"frame_size\":%u}}",
                    request_id,
                    static_cast<unsigned long long>(Capture::bootId()),
                    capture.state_revision,
                    static_cast<unsigned long long>(capture.run_id),
                    capture.start_sequence,
                    static_cast<unsigned long long>(capture.started_us),
                    static_cast<unsigned long long>(capture.deadline_us),
                    static_cast<unsigned>(Capture::FRAME_SIZE));
            }
        }
    } else if (strcmp(command, "capture.stop") == 0) {
        char run_id_text[24] = {};
        if (!copyJsonString(
                json,
                "$.arguments.run_id",
                run_id_text,
                sizeof(run_id_text))) {
            formatErrorResponse(request_id, "invalid_argument", "run_id is required");
        } else {
            char* end = nullptr;
            const uint64_t run_id = strtoull(run_id_text, &end, 16);
            Capture::CaptureStatus capture = {};
            if (end == run_id_text || *end != '\0' || run_id == 0) {
                formatErrorResponse(request_id, "invalid_argument", "run_id is invalid");
            } else if (!Capture::stopRecording(run_id, capture)) {
                formatErrorResponse(request_id, "run_not_found", "capture run not found");
            } else {
                snprintf(
                    s_control_response,
                    sizeof(s_control_response),
                    "{\"api_version\":1,\"request_id\":\"%s\","
                    "\"accepted\":true,\"code\":\"ok\",\"message\":\"\","
                    "\"boot_id\":\"%016llx\",\"state_revision\":%u,"
                    "\"result\":{\"run_id\":\"%016llx\",\"phase\":\"%s\","
                    "\"last_sequence\":%u}}",
                    request_id,
                    static_cast<unsigned long long>(Capture::bootId()),
                    capture.state_revision,
                    static_cast<unsigned long long>(capture.run_id),
                    capturePhaseName(capture.phase),
                    capture.last_sequence);
            }
        }
    } else if (strcmp(command, "shot.status") == 0) {
        size_t slen = 0;
        Capture::getShotWire(slen);
        const int length = snprintf(
            s_control_response, sizeof(s_control_response),
            "{\"api_version\":1,\"request_id\":\"%s\",\"accepted\":true,\"code\":\"ok\","
            "\"message\":\"\",\"result\":{\"has_snapshot\":%s,\"last_shot_id\":%u,"
            "\"length\":%u,\"capacity\":%u,\"channels\":%u,\"snap_version\":%u}}",
            request_id,
            Capture::hasShotSnapshot() ? "true" : "false",
            static_cast<unsigned>(Capture::lastShotId()),
            static_cast<unsigned>(slen),
            static_cast<unsigned>(Capture::SHOT_CAPACITY),
            static_cast<unsigned>(Capture::SHOT_CHANNELS),
            static_cast<unsigned>(Capture::SHOT_SNAPSHOT_VERSION));
        checkControlFormat(length, request_id);
    } else if (strcmp(command, "shot.snapshot") == 0) {
        size_t blob_len = 0;
        const uint8_t* blob = Capture::getShotWire(blob_len);
        if (blob == nullptr || blob_len == 0) {
            formatErrorResponse(request_id, "no_snapshot",
                                "no frozen shot snapshot available");
        } else {
            // Paged byte-range pull: the Mongoose StaticHeap is small (12 KB) and shared
            // across connections, so a full multi-KB snapshot cannot be sent in one binary
            // frame. The host requests successive CHUNK_SIZE byte windows (offset) and
            // concatenates them.
            long offset = mg_json_get_long(json, "$.arguments.offset", 0);
            if (offset < 0) offset = 0;
            const size_t off = static_cast<size_t>(offset);
            size_t chunk = (off >= blob_len) ? 0 : (blob_len - off);
            if (chunk > CHUNK_SIZE) chunk = CHUNK_SIZE;
            const int length = snprintf(
                s_control_response, sizeof(s_control_response),
                "{\"api_version\":1,\"request_id\":\"%s\",\"accepted\":true,\"code\":\"ok\","
                "\"message\":\"\",\"result\":{\"shot_id\":%u,\"offset\":%u,\"chunk_len\":%u,"
                "\"total_length\":%u,\"encoding\":\"%s\"}}",
                request_id, static_cast<unsigned>(Capture::lastShotId()),
                static_cast<unsigned>(off), static_cast<unsigned>(chunk),
                static_cast<unsigned>(blob_len),
                chunk > 0 ? "binary_follows" : "complete");
            checkControlFormat(length, request_id);
            sendControlText(connection, s_control_response, strlen(s_control_response));
            if (chunk > 0) {
                mg_ws_send(connection, blob + off, chunk, WEBSOCKET_OP_BINARY);
            }
            return;
        }
    } else if (
        strncmp(command, "actuation.", 10) == 0 ||
        strncmp(command, "recipe.", 7) == 0 ||
        strncmp(command, "run.", 4) == 0 ||
        strncmp(command, "candidate.", 10) == 0) {
        formatErrorResponse(
            request_id,
            "feature_disabled",
            "the requested control feature is disabled");
    } else {
        formatErrorResponse(request_id, "unsupported_command", "command is not supported");
    }

    cacheAndSend(connection, request_id, request_hash, s_control_response);
}

static void handleCaptureSubscription(
    struct mg_connection* connection,
    struct mg_str json) {
    char command[COMMAND_SIZE + 1] = {};
    char run_id_text[24] = {};
    if (mg_json_get_long(json, "$.api_version", -1) != Capture::API_VERSION ||
        !copyJsonString(json, "$.command", command, sizeof(command)) ||
        strcmp(command, "capture.subscribe") != 0) {
        static const char response[] =
            "{\"api_version\":1,\"accepted\":false,"
            "\"code\":\"invalid_argument\",\"message\":\"invalid subscription\"}";
        mg_ws_send(connection, response, sizeof(response) - 1, WEBSOCKET_OP_TEXT);
        return;
    }

    uint64_t requested_run_id = 0;
    if (copyJsonString(
            json,
            "$.run_id",
            run_id_text,
            sizeof(run_id_text)) &&
        run_id_text[0] != '\0') {
        char* end = nullptr;
        requested_run_id = strtoull(run_id_text, &end, 16);
        if (end == run_id_text || *end != '\0') {
            requested_run_id = 0;
        }
    }

    const Capture::CaptureStatus capture = Capture::getCaptureStatus();
    if (requested_run_id != 0 && requested_run_id != capture.run_id) {
        static const char response[] =
            "{\"api_version\":1,\"accepted\":false,\"code\":\"run_not_found\","
            "\"message\":\"capture run not found\"}";
        mg_ws_send(connection, response, sizeof(response) - 1, WEBSOCKET_OP_TEXT);
        return;
    }

    if (s_telemetry_connection != nullptr &&
        s_telemetry_connection != connection) {
        s_telemetry_connection->is_closing = 1;
    }
    s_telemetry_connection = connection;
    s_subscribed_run_id = requested_run_id;
    if (requested_run_id != 0) {
        s_telemetry_expected = true;
    }

    const uint32_t current_sequence = Capture::currentSequence();
    const uint32_t oldest_sequence = Capture::oldestSequence();
    const long from_sequence = mg_json_get_long(json, "$.from_sequence", 0);
    const uint32_t requested_sequence =
        from_sequence > 0 ? static_cast<uint32_t>(from_sequence) : current_sequence + 1;
    const bool resume_available =
        requested_sequence <= current_sequence + 1 &&
        (requested_sequence == current_sequence + 1 ||
         requested_sequence >= oldest_sequence);
    char response[320] = {};
    snprintf(
        response,
        sizeof(response),
        "{\"api_version\":1,\"accepted\":true,\"code\":\"ok\","
        "\"boot_id\":\"%016llx\",\"run_id\":\"%016llx\","
        "\"schema_version\":3,\"frame_size\":%u,\"nominal_rate_hz\":10,"
        "\"current_sequence\":%u,\"oldest_available_sequence\":%u,"
        "\"resume_available\":%s}",
        static_cast<unsigned long long>(Capture::bootId()),
        static_cast<unsigned long long>(capture.run_id),
        static_cast<unsigned>(Capture::FRAME_SIZE),
        current_sequence,
        oldest_sequence,
        resume_available ? "true" : "false");
    mg_ws_send(connection, response, strlen(response), WEBSOCKET_OP_TEXT);
}
#endif

static void handleDashboardMessage(
    struct mg_connection* connection,
    const char* message,
    size_t length) {
    // Simple text commands:
    // "get"  -> send latest SensorPacket (binary)
    // "meta" -> send MetadataPacket (binary)
    // "pidN" -> send PidParamPacket for id N (binary)
    // "brew" -> send BrewStatsPacket (binary)
    if (commandEquals(message, length, "get")) {
        SensorPacket packet = {};
        packSensorPacket(packet);
        mg_ws_send(connection, &packet, sizeof(packet), WEBSOCKET_OP_BINARY);
    } else if (commandEquals(message, length, "meta")) {
        MetadataPacket packet = {};
        packMetadataPacket(packet);
        mg_ws_send(connection, &packet, sizeof(packet), WEBSOCKET_OP_BINARY);
    } else if (length == 4 && memcmp(message, "pid", 3) == 0 &&
               message[3] >= '0' && message[3] <= '9') {
        PidParamPacket packet = {};
        packPidParamPacket(packet, static_cast<uint8_t>(message[3] - '0'));
        mg_ws_send(connection, &packet, sizeof(packet), WEBSOCKET_OP_BINARY);
    } else if (commandEquals(message, length, "brew")) {
        BrewStatsPacket packet = {};
        packBrewStatsPacket(packet);
        mg_ws_send(connection, &packet, sizeof(packet), WEBSOCKET_OP_BINARY);
    }
    // Unknown dashboard text frames remain ignored for compatibility.
}

static void mongooseEvent(
    struct mg_connection* connection,
    int event,
    void* event_data) {
    if (event == MG_EV_WS_MSG) {
        struct mg_ws_message* message =
            reinterpret_cast<struct mg_ws_message*>(event_data);
        const ConnectionRole role = getRole(connection);
        if (role == ConnectionRole::Dashboard) {
            handleDashboardMessage(
                connection,
                message->data.buf,
                message->data.len);
#if CONFIG_ENABLE_CONTROL_API
        } else if (role == ConnectionRole::Control) {
            handleControlMessage(connection, message->data);
        } else if (role == ConnectionRole::Capture) {
            handleCaptureSubscription(connection, message->data);
#endif
        }
        return;
    }

    if (event == MG_EV_HTTP_MSG) {
        struct mg_http_message* message =
            reinterpret_cast<struct mg_http_message*>(event_data);

        // WebSocket upgrade on /ws.
        if (mg_strcmp(message->uri, MG_C_STR("/ws")) == 0) {
            setRole(connection, ConnectionRole::Dashboard);
            mg_ws_upgrade(connection, message, nullptr);
            return;
        }
#if CONFIG_ENABLE_CONTROL_API
        if (mg_strcmp(message->uri, MG_C_STR("/api/v1/control")) == 0) {
            if (s_control_connection != nullptr &&
                s_control_connection != connection) {
                s_control_connection->is_closing = 1;
            }
            setRole(connection, ConnectionRole::Control);
            s_control_connection = connection;
            mg_ws_upgrade(connection, message, nullptr);
            return;
        }
        if (mg_strcmp(message->uri, MG_C_STR("/api/v1/capture")) == 0) {
            setRole(connection, ConnectionRole::Capture);
            mg_ws_upgrade(connection, message, nullptr);
            return;
        }
#endif

        if (mg_strcmp(message->uri, MG_C_STR("/")) == 0) {
            const uint8_t* body = data::index_html_bytes;
            const size_t body_length = static_cast<size_t>(data::index_html_size);
            // Create connection state and store it in fn_data.
            ConnState* state =
                static_cast<ConnState*>(mg_calloc(1, sizeof(ConnState)));
            if (state == nullptr) {
                mg_http_reply(
                    connection,
                    500,
                    "Content-Type: text/plain\r\n",
                    "Out of memory");
                return;
            }
            state->data = body;
            state->len = body_length;
            connection->fn_data = state;

            // Send headers with chunked transfer and Connection: close.
            mg_http_reply(
                connection,
                200,
                "Content-Type: text/html\r\n"
                "Cache-Control: no-cache\r\n"
                "Transfer-Encoding: chunked\r\n"
                "Connection: close\r\n",
                "");

            // Send first chunk, keeping chunks reasonably small.
            const size_t first =
                state->len > CHUNK_SIZE ? CHUNK_SIZE : state->len;
            if (first > 0) {
                mg_http_write_chunk(
                    connection,
                    reinterpret_cast<const char*>(state->data),
                    first);
                state->off = first;
            }
            if (state->off >= state->len) {
                // If finished, terminate chunking and free connection state.
                mg_http_write_chunk(connection, "", 0);
                mg_free(state);
                connection->fn_data = nullptr;
            }
            return;
        }

        mg_http_reply(
            connection,
            404,
            "Content-Type: text/plain\r\n",
            "Not found");
        return;
    }

    if (event == MG_EV_WRITE) {
        ConnState* state = static_cast<ConnState*>(connection->fn_data);
        if (state != nullptr) {
            const size_t remaining = state->len - state->off;
            if (remaining > 0) {
                const size_t chunk =
                    remaining > CHUNK_SIZE ? CHUNK_SIZE : remaining;
                mg_http_write_chunk(
                    connection,
                    reinterpret_cast<const char*>(state->data + state->off),
                    chunk);
                state->off += chunk;
            }
            if (state->off >= state->len) {
                mg_http_write_chunk(connection, "", 0);
                mg_free(state);
                connection->fn_data = nullptr;
            }
        }
        return;
    }

    if (event == MG_EV_CLOSE) {
#if CONFIG_ENABLE_CONTROL_API
        if (connection == s_control_connection) {
            s_control_connection = nullptr;
        }
        if (connection == s_telemetry_connection) {
            s_telemetry_connection = nullptr;
            s_subscribed_run_id = 0;
        }
#endif
        ConnState* state = static_cast<ConnState*>(connection->fn_data);
        if (state != nullptr) {
            mg_free(state);
            connection->fn_data = nullptr;
        }
    }
}

#if CONFIG_ENABLE_CONTROL_API
static void publishTelemetry() {
    Capture::Frame frame = {};
    while (Capture::popFrame(frame)) {
        const bool requested =
            s_subscribed_run_id == 0 ||
            (frame.run_id != 0 && frame.run_id == s_subscribed_run_id);
        if (s_telemetry_connection == nullptr) {
            if (s_telemetry_expected && frame.run_id != 0) {
                Capture::noteNetworkDrop();
            }
        } else if (requested) {
            if (s_telemetry_connection->send.len >
                CONFIG_CAPTURE_SEND_BACKLOG_BYTES) {
                Capture::noteNetworkDrop();
                s_telemetry_connection->is_closing = 1;
                s_telemetry_connection = nullptr;
            } else if (Capture::encodeFrame(
                           frame,
                           s_wire_frame,
                           sizeof(s_wire_frame))) {
                mg_ws_send(
                    s_telemetry_connection,
                    s_wire_frame,
                    sizeof(s_wire_frame),
                    WEBSOCKET_OP_BINARY);
            } else {
                Capture::noteNetworkDrop();
            }
        }

        if ((frame.flags & Capture::CaptureFinal) != 0) {
            s_telemetry_expected = false;
        }
    }
}

static void publishControlEvent() {
    if (s_control_connection == nullptr ||
        s_control_connection->send.len > CONFIG_CAPTURE_SEND_BACKLOG_BYTES) {
        return;
    }

    Capture::Event event = {};
    if (!Capture::popEvent(event)) {
        return;
    }

    const char* event_name =
        event.type == Capture::EventType::CaptureStarted
            ? "capture.started"
            : "capture.stopped";
    char response[360] = {};
    snprintf(
        response,
        sizeof(response),
        "{\"api_version\":1,\"event\":\"%s\",\"boot_id\":\"%016llx\","
        "\"run_id\":\"%016llx\",\"firmware_timestamp_us\":%llu,"
        "\"capture_sequence\":%u,\"state_revision\":%u,\"reason\":\"%s\"}",
        event_name,
        static_cast<unsigned long long>(Capture::bootId()),
        static_cast<unsigned long long>(event.run_id),
        static_cast<unsigned long long>(event.timestamp_us),
        event.capture_sequence,
        event.state_revision,
        captureStopReasonName(event.reason));
    mg_ws_send(
        s_control_connection,
        response,
        strlen(response),
        WEBSOCKET_OP_TEXT);
}
#endif

static void mongooseTask(void* argument) {
    (void)argument;
    s_mg_running = true;
    while (s_mg_running) {
        mg_mgr_poll(&s_mgr, 20);
#if CONFIG_ENABLE_CONTROL_API
        publishTelemetry();
        publishControlEvent();
#endif
    }
    mg_mgr_free(&s_mgr);
    s_listener = nullptr;
#if CONFIG_ENABLE_CONTROL_API
    s_control_connection = nullptr;
    s_telemetry_connection = nullptr;
#endif
    s_mg_task = nullptr;
    vTaskDelete(nullptr);
}

static void disconnectHandler(
    void* argument,
    esp_event_base_t event_base,
    int32_t event_id,
    void* event_data) {
    (void)argument;
    (void)event_base;
    (void)event_id;
    (void)event_data;
    Debug.println("Stopping webserver");

    if (s_mg_task != nullptr) {
        s_mg_running = false;
        // Wait for the task to exit with a short timeout loop.
        for (int i = 0; i < 50 && s_mg_task != nullptr; ++i) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

static void connectHandler(
    void* argument,
    esp_event_base_t event_base,
    int32_t event_id,
    void* event_data) {
    (void)argument;
    (void)event_base;
    (void)event_id;
    (void)event_data;
    if (s_mg_task != nullptr) {
        return;
    }

    mg_log_set(MG_LL_ERROR);
    // Reset the local heap.
    heap.reset();
    mg_mgr_init(&s_mgr);
    s_listener = mg_http_listen(
        &s_mgr,
        "http://0.0.0.0:80",
        mongooseEvent,
        nullptr);
    if (s_listener == nullptr) {
        Debug.println("Mongoose: failed to bind");
        mg_mgr_free(&s_mgr);
        return;
    }

    xTaskCreate(
        mongooseTask,
        "mongoose",
        4 * 1024,
        nullptr,
        TASK_PRIORITY_NETWORK,
        &s_mg_task);
    Debug.println("Webserver started");
}

void WebSrv::setup() {
    ESP_ERROR_CHECK(esp_event_handler_register(
        IP_EVENT,
        IP_EVENT_STA_GOT_IP,
        &connectHandler,
        nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(
        WIFI_EVENT,
        WIFI_EVENT_STA_DISCONNECTED,
        &disconnectHandler,
        nullptr));
}

void WebSrv::stop() {
    s_mg_running = false;
}

void WebSrv::process() {}
