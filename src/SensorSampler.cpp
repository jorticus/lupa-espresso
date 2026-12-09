#include <Arduino.h>
#include <esp_timer.h>
#include <string.h>

#include "Adafruit_MAX31865.h"
#include "BrewControl.h"
#include "Debug.h"
#include "PressureTransducer.h"
#include "PulseCounter.h"
#include "SensorSampler.h"
#include "Task.h"
#include "config.h"
#include "fir.h"
#include "hardware.h"
#include "value_array.h"
#if CONFIG_ENABLE_CONTROL_API
#include "Telemetry.h"
#endif

#define PREHEAT_TEMPERATURE_C (CONFIG_HX_BREW_TEMPERATURE_C - 5.0f)

extern Adafruit_MAX31865 rtd1;
extern Adafruit_MAX31865 rtd2;
extern PressureTransducer pressure;

#if defined(LUPA_V1)
volatile bool g_isWaterTankLow = false;
#endif

namespace SensorSampler {

// Circular buffers for storing historical sensor readings.
// These are used to render graphs in the UI
static ValueArray<float, numSamples> temperatureSamples;
static ValueArray<float, numSamples> temperatureSamples2;
static ValueArray<float, numSamples> pressureSamples;
static ValueArray<float, numSamples> flowSamples;
static PulseCounter PulseCounter1;
static PulseCounter PulseCounter2;

const ValueArray<float, numSamples>& getHxTemperatureSamples() {
    return temperatureSamples;
}

const ValueArray<float, numSamples>& getBoilerTemperatureSamples() {
    return temperatureSamples2;
}

const ValueArray<float, numSamples>& getPressureSamples() {
    return pressureSamples;
}

const ValueArray<float, numSamples>& getFlowSamples() {
    return flowSamples;
}

static bool s_hx_available = false;
static bool s_boiler_available = false;
static bool s_pressure_available = false;
static bool s_flow_available = false;

static bool s_hx_valid = false;
static bool s_boiler_valid = false;
static bool s_pressure_valid = false;
static bool s_flow_valid = false;
static bool s_is_flowing = false;
static portMUX_TYPE s_volumeMux = portMUX_INITIALIZER_UNLOCKED;

// https://wirelesslibrary.labs.b-com.com/FIRfilterdesigner/#/#result-container
static const float filter_21tap_10hz[] = {
    // 0.5-10Hz @ 100Hz sample
    0.00434242941534996f, 0.008949466084110017f, 0.015604865894648115f,
    0.025553833195889674f, 0.03669107854100511f, 0.04997034706423948f,
    0.06273586677719478f, 0.07524549489402194f, 0.08472427725410565f,
    0.09148873683644758f, 0.09336684579062392f, 0.09148873683644758f,
    0.08472427725410565f, 0.07524549489402194f, 0.06273586677719478f,
    0.04997034706423948f, 0.03669107854100511f, 0.025553833195889674f,
    0.015604865894648115f, 0.008949466084110017f, 0.00434242941534996f,
};

static const float filter_41tap_20hz[] = {
    0.000013852416495175956f, -0.0005731238127494758f, -0.0009721997930380986f,
    -0.00039876522390940147f, 0.0015930558424190862f, 0.0035931092532572894f,
    0.002749971869114803f, -0.0023913231618499036f, -0.00876755135029208f,
    -0.009422988391486293f, 0.0004666650013959363f, 0.01636373968020993f,
    0.023898422721952334f, 0.009361110013097404f, -0.02483789795201317f,
    -0.05355958127324209f, -0.04126902294878148f, 0.03159907402929509f,
    0.14754130006838131f, 0.25526633301692403f, 0.29914396401895105f,
    0.25526633301692403f, 0.14754130006838131f, 0.03159907402929509f,
    -0.04126902294878148f, -0.05355958127324209f, -0.02483789795201317f,
    0.009361110013097404f, 0.023898422721952334f, 0.01636373968020993f,
    0.0004666650013959363f, -0.009422988391486293f, -0.00876755135029208f,
    -0.0023913231618499036f, 0.002749971869114803f, 0.0035931092532572894f,
    0.0015930558424190862f, -0.00039876522390940147f,
    -0.0009721997930380986f, -0.0005731238127494758f,
    0.000013852416495175956f,
};

static const float filter_21tap_20hz[] = {
    // Sample rate: 10Hz
    // Symmetric, 21 taps
    // Pass Band: 0-2Hz, 0.1 ripple
    // Stop Band: 2.5-5Hz, -40dB
    0.03545137019649825f, -0.0022262708339058795f, -0.034990888681942306f,
    -0.021822371807547182f, 0.03237086731810076f, 0.03566348010931214f,
    -0.048490211874641614f, -0.09471486749562563f, 0.045288533737803296f,
    0.30932157253256914f, 0.4456425549907703f, 0.30932157253256914f,
    0.045288533737803296f, -0.09471486749562563f, -0.048490211874641614f,
    0.03566348010931214f, 0.03237086731810076f, -0.021822371807547182f,
    -0.034990888681942306f, -0.0022262708339058795f, 0.03545137019649825f,
};

static const float filter_21tap_1Hz[] = {
    // Sample rate: 10Hz
    // Symmetric, 21 taps
    // Pass Band: 0-1Hz, 1Hz ripple
    // Stop Band: 2.5-5Hz, -60dB
    0.001465356455737356f, 0.005946307256892348f, 0.010949886826641072f,
    0.007317673377397633f, -0.012924269445836039f, -0.04020894607521747f,
    -0.04139075948899614f, 0.018310463615369015f, 0.13680053545393453f,
    0.2593177467532354f, 0.3116728085909527f, 0.2593177467532354f,
    0.13680053545393453f, 0.018310463615369015f, -0.04139075948899614f,
    -0.04020894607521747f, -0.012924269445836039f, 0.007317673377397633f,
    0.010949886826641072f, 0.005946307256892348f, 0.001465356455737356f,
};

static const float filter_21tap_1p2Hz[] = {
    // Sample rate: 10Hz
    // Symmetric, 21 taps
    // Pass Band: 0-0.5Hz, 1Hz ripple
    // Stop Band: 1.2-5Hz, -60dB
    -0.0001765242939152268f, 0.004401257856427506f, 0.011006069982754735f,
    0.022423968669624268f, 0.03866768524989652f, 0.059048935435686956f,
    0.0818098105491962f, 0.10429767844259977f, 0.12342079736957758f,
    0.1362809596254636f, 0.14081655316434108f, 0.1362809596254636f,
    0.12342079736957758f, 0.10429767844259977f, 0.0818098105491962f,
    0.059048935435686956f, 0.03866768524989652f, 0.022423968669624268f,
    0.011006069982754735f, 0.004401257856427506f, -0.0001765242939152268f,
};

static const float filter_11tap_1hz[] = {
    // Sample rate: 10Hz
    // Symmetric, 11 taps
    // Pass Band: 0-1Hz, 0.1Hz ripple
    // Stop Band: 2.5-5Hz, -60dB
    // NOTE: Using 11 taps gives us a faster response time
    -0.017761211782565366f, -0.023388527987987403f, 0.02182651994577536f,
    0.13593660665383586f, 0.2678079051444623f, 0.32697267711600697f,
    0.2678079051444623f, 0.13593660665383586f, 0.02182651994577536f,
    -0.023388527987987403f, -0.017761211782565366f,
};

static const float filter_11tap_0p5hz[] = {
    // Sample rate: 10Hz
    // Symmetric, 11 taps
    // Pass Band: 0-0.6Hz, 0.5Hz ripple
    // Stop Band: 1-5Hz, -40dB
    0.06750407977332626f, 0.06447378522564463f, 0.08602036182482176f,
    0.10434577815450256f, 0.11664142455124397f, 0.12098301069687106f,
    0.11664142455124397f, 0.10434577815450256f, 0.08602036182482176f,
    0.06447378522564463f, 0.06750407977332626f,
};

static const float filter_11tap_2hz[] = {
    // Sample rate: 100Hz
    // Symmetric, 11 taps
    // Pass Band: 0-2Hz, 0.5Hz ripple
    // Stop Band: 20-50Hz, -40dB
    0.008781172584127157f, 0.03397045986906245f, 0.07521111897851179f,
    0.1272020312087974f, 0.16957364237449396f, 0.18701713727754435f,
    0.16957364237449396f, 0.1272020312087974f, 0.07521111897851179f,
    0.03397045986906245f, 0.008781172584127157f,
};

static const float filter_21tap_5hz[] = {
    0.04970840507037454f, 0.02432910126303465f, 0.029393020463172576f,
    0.034442051358810365f, 0.03929393287595301f, 0.04379242949355152f,
    0.04772232341361974f, 0.05097417933381713f, 0.05339159902528805f,
    0.05488367919912227f, 0.055399526352131044f, 0.05488367919912227f,
    0.05339159902528805f, 0.05097417933381713f, 0.04772232341361974f,
    0.04379242949355152f, 0.03929393287595301f, 0.034442051358810365f,
    0.029393020463172576f, 0.02432910126303465f, 0.04970840507037454f,
};

// Automatic FIR filters of type FirFilter<N_TAPS> { taps }
// This filter is retained for compatibility. At the actual 10 Hz sample rate,
// its 21 taps introduce approximately one second of group delay.
static auto s_pressure_filter = MAKE_FIR_FILTER(filter_21tap_10hz);
static auto s_hx_filter = MAKE_FIR_FILTER(filter_21tap_10hz);
static auto s_boiler_filter = MAKE_FIR_FILTER(filter_21tap_10hz);

static float s_pressure_filtered_bar = 0.0f;
static float s_pressure_raw_absolute_bar = 0.0f;
static int32_t s_pressure_raw_counts = 0;
static uint64_t s_pressure_timestamp_us = 0;

static uint16_t s_hx_raw_code = 0;
static float s_hx_raw_temperature_c = 0.0f;
static float s_hx_filtered_temperature_c = 0.0f;
static uint64_t s_hx_timestamp_us = 0;

static uint16_t s_boiler_raw_code = 0;
static float s_boiler_raw_temperature_c = 0.0f;
static float s_boiler_filtered_temperature_c = 0.0f;
static uint64_t s_boiler_timestamp_us = 0;

static float s_flow1_rate_ml_s = 0.0f;
static float s_flow2_rate_ml_s = 0.0f;
static float s_flow1_total_ml = 0.0f;
static float s_flow2_total_ml = 0.0f;
static float s_total_flow_volume_ml = 0.0f;
// Net group volume = integral of max(0, flow1 - flow2): water actually delivered to the group head
// (pump throughput MINUS the OPV recirculation return). The flow1-only total over-reports cup volume
// whenever the OPV is returning flow. Clamped per-tick to be monotonic (a shot's delivered volume
// never decreases, even if flow2 momentarily exceeds flow1 during a pump-off bleed).
static float s_net_flow_volume_ml = 0.0f;

// Sliding-window flow-rate smoothing (S35 fix). The flow meter is coarse (~6 raw edges/mL), so a
// single 100 ms window catches only 1-7 edges at brew/full flow -> the per-window rate is quantized
// in ~1.6 mL/s steps and swings >2x window-to-window (aliased against the ~50 Hz vibratory-pump
// stroke). Feeding that raw to the controller's G_hat/feed-forward caused a mid-shot pressure
// collapse (S34). We instead sum raw edges over the last FLOW_SLIDING_WINDOWS sampler windows and
// divide by the summed duration -> a smooth, accurate rate (validated on real data: std 1.68 ->
// 0.94 mL/s, worst under-read 3.16 -> 4.69). The raw per-window frequency is still published in
// telemetry for diagnostics; only the CONTROLLER-facing rate + volume integral use the sliding value.
static constexpr size_t FLOW_SLIDING_WINDOWS = 5;   // ~500 ms
static uint32_t s_flow1_edge_hist[FLOW_SLIDING_WINDOWS] = {};
static uint32_t s_flow1_dur_hist[FLOW_SLIDING_WINDOWS] = {};
static uint32_t s_flow2_edge_hist[FLOW_SLIDING_WINDOWS] = {};
static uint32_t s_flow2_dur_hist[FLOW_SLIDING_WINDOWS] = {};
static size_t s_flow_hist_pos = 0;
static bool s_flow_hist_filled = false;

// Push one window into the ring and return the sliding rate (mL/s) over the accumulated windows.
static float slidingFlowRate(uint32_t* edge_hist, uint32_t* dur_hist, size_t pos, bool filled,
                             uint32_t edge_count, uint32_t duration_us, float ml_per_edge) {
    edge_hist[pos] = edge_count;
    dur_hist[pos] = duration_us;
    const size_t n = filled ? FLOW_SLIDING_WINDOWS : (pos + 1);
    uint64_t sum_edges = 0, sum_dur = 0;
    for (size_t i = 0; i < n; i++) { sum_edges += edge_hist[i]; sum_dur += dur_hist[i]; }
    if (sum_dur == 0) return 0.0f;
    return static_cast<float>(sum_edges) * 1000000.0f / static_cast<float>(sum_dur) * ml_per_edge;
}

// Conversion of Hz to normalized reading [0.0,1.0] used a typical reading
// of 40Hz for maximum flow (0.025f).
// Calibration to mL/s came from total-volume calibration and included the
// 10Hz sample rate (0.5f * 10.0f). Not really sure why 0.5 works, but the
// original reading checked out.
// Flow 2 additionally used 1.111f so f2 == f1 when water can only leave via
// the return path and not the grouphead.
// Gravimetric calibration (2026-08-22, group open, 100% duty, primed, 3 pours,
// least-squares through origin): flow1 = 0.1597 mL per raw edge (was 0.125, a
// 1.277x correction). Flow 2 scaled by the same factor, preserving the 1.111
// f2/f1 ratio: 0.138875 * 1.277 = 0.17736.
static constexpr float FLOW1_ML_PER_RAW_EDGE = 0.15968f;
static constexpr float FLOW2_ML_PER_RAW_EDGE = 0.17736f;
static constexpr uint32_t SAMPLE_RATE_MS = 100;

// Pressure oversample-and-average (digital anti-alias of the ~50 Hz vibratory-pump
// pulsation). The Xidibei sensor converts at ~214 Hz (measured), so we take several
// fresh sub-samples per 100 ms tick, spread over >=1 pump period, and average them.
// CRITICAL: we YIELD (vTaskDelay) while each conversion runs instead of busy-polling
// I2C. The sampler is the highest-priority task on core 1; busy-polling for tens of
// ms would starve the control/IO/heat tasks. All bounds below protect the 100 ms tick.
static constexpr uint32_t PRESSURE_OVERSAMPLE_COUNT = 8;      // sub-samples per tick
static constexpr uint32_t PRESSURE_SUBSAMPLE_MS = 5;         // yield per conversion (>~4.7ms)
static constexpr uint32_t PRESSURE_OVERSAMPLE_BUDGET_US = 70000; // hard wall-clock cap
static constexpr uint32_t PRESSURE_READY_GUARD = 20;        // bounded readiness spin

static TimerHandle_t s_timer = nullptr;
static TaskHandle_t s_sampler_task = nullptr;
static volatile bool s_sampling_enabled = false;
static uint32_t s_acquisition_sequence = 0;
static uint32_t s_missed_sampler_ticks = 0;
static uint64_t s_last_sampler_timestamp_us = 0;

bool isMaxSampleReady() {
    return digitalRead(MAX_RDY) == LOW;
}

static float calculateRtdTemperature(float rtd_raw) {
    // Doesn't matter if we use RTD1 or RTD2 here; the calculation is the same.
    const float temperature = rtd1.calculateTemperature(
        rtd_raw,
        RTD_NOMINAL_RESISTANCE,
        RTD_REFERENCE_RESISTANCE);
    // Correction factor from real-life RTD measurements.
    return (temperature * 1.024f) - 1.38f;
}

static void onSamplerTimer(TimerHandle_t timer) {
    (void)timer;
    xTaskNotifyGive(s_sampler_task);
}

static uint32_t saturatingDuration(uint64_t duration_us) {
    return duration_us > UINT32_MAX
        ? UINT32_MAX
        : static_cast<uint32_t>(duration_us);
}

#if CONFIG_ENABLE_CONTROL_API
static void populateTelemetrySnapshot(
    Telemetry::Sample& snapshot,
    uint64_t sampler_timestamp_us,
    uint32_t acquisition_dt_us) {
    snapshot = {};
    snapshot.acquisition_sequence = s_acquisition_sequence;
    snapshot.acquisition_dt_us = acquisition_dt_us;
    snapshot.missed_sampler_ticks = s_missed_sampler_ticks;
    snapshot.sampler_timestamp_us = sampler_timestamp_us;
    snapshot.pressure_timestamp_us = s_pressure_timestamp_us;
    snapshot.hx_timestamp_us = s_hx_timestamp_us;
    snapshot.boiler_timestamp_us = s_boiler_timestamp_us;
    snapshot.pressure_raw_counts = s_pressure_raw_counts;
    snapshot.pressure_raw_absolute_bar = s_pressure_raw_absolute_bar;
    snapshot.pressure_filtered_bar = s_pressure_filtered_bar;
    snapshot.flow1_calibrated_ml_s = s_flow1_rate_ml_s;
    snapshot.flow2_calibrated_ml_s = s_flow2_rate_ml_s;
    snapshot.hx_raw_code = s_hx_raw_code;
    snapshot.boiler_raw_code = s_boiler_raw_code;
    snapshot.hx_raw_temperature_c = s_hx_raw_temperature_c;
    snapshot.hx_filtered_temperature_c = s_hx_filtered_temperature_c;
    snapshot.boiler_raw_temperature_c = s_boiler_raw_temperature_c;
    snapshot.boiler_filtered_temperature_c = s_boiler_filtered_temperature_c;
    snapshot.pressure_valid = s_pressure_valid;
    snapshot.pressure_filter_ready = s_pressure_filter.isReady();
    snapshot.hx_valid = s_hx_valid;
    snapshot.hx_filter_ready = s_hx_filter.isReady();
    snapshot.boiler_valid = s_boiler_valid;
    snapshot.boiler_filter_ready = s_boiler_filter.isReady();

    portENTER_CRITICAL(&s_volumeMux);
    snapshot.flow1_total_ml = s_flow1_total_ml;
    snapshot.flow2_total_ml = s_flow2_total_ml;
    snapshot.total_flow_volume_ml = s_total_flow_volume_ml;
    portEXIT_CRITICAL(&s_volumeMux);
}
#endif

// Oversample-and-average the pressure sensor within the sampler tick. Digitally
// anti-aliases the ~50 Hz vibratory-pump pulsation using the sensor's ~214 Hz
// conversion rate, producing a clean value for control/telemetry/UI/interlocks.
// Runs in the sampler task (sole owner of the pressure I2C bus). YIELDS during each
// conversion rather than busy-polling, so it does not starve lower-priority tasks.
// Fully bounded (count, per-sample readiness guard, wall-clock budget) so it can
// never overrun the 100 ms tick. Uses only scalar locals (no heap, no stack arrays).
static void samplePressureOversampled() {
    float sum = 0.0f;
    uint32_t count = 0;
    int32_t last_raw = 0;
    uint64_t last_ts = 0;
    const uint64_t t_start = esp_timer_get_time();
    const uint64_t deadline = t_start + PRESSURE_OVERSAMPLE_BUDGET_US;
    for (uint32_t i = 0; i < PRESSURE_OVERSAMPLE_COUNT; i++) {
        if (esp_timer_get_time() >= deadline) {
            break;  // protect the 100 ms tick budget
        }

        // A failed start means the I2C bus/sensor is not responding; abort rather
        // than read a stale register and count it as fresh.
        if (!pressure.startSample()) {
            break;
        }

        // Yield while the sensor converts (~4.7 ms). Frees the CPU for the control/
        // I/O/heat tasks instead of busy-polling I2C at the highest priority.
        // max(1,...) guards against a 0-tick delay on low FreeRTOS tick rates.
        vTaskDelay(pdMS_TO_TICKS(PRESSURE_SUBSAMPLE_MS) > 0
                       ? pdMS_TO_TICKS(PRESSURE_SUBSAMPLE_MS)
                       : 1);

        // Bounded readiness check: capped by BOTH an iteration guard AND the
        // wall-clock deadline, so an unresponsive sensor cannot stall the tick.
        bool ready = false;
        for (uint32_t guard = 0;
             guard < PRESSURE_READY_GUARD && esp_timer_get_time() < deadline;
             guard++) {
            if (pressure.isSampleReady()) {
                ready = true;
                break;
            }
        }

        if (!ready) {
            break;  // conversion not complete in time; do not read a stale value
        }

        const PressureSensor::Sample s = pressure.readSample();
        if (s.is_valid) {
            sum += s.pressure * 0.0001f;
            last_raw = s.raw_pressure_counts;
            last_ts = s.read_timestamp_us;
            count++;
        }
    }

    s_pressure_valid = count > 0;
    if (count > 0) {
        s_pressure_raw_counts = last_raw;
        s_pressure_raw_absolute_bar = sum / static_cast<float>(count);
        s_pressure_timestamp_us = last_ts;
        s_pressure_filter.add(s_pressure_raw_absolute_bar);
        if (s_pressure_filter.isReady()) {
            s_pressure_filtered_bar = s_pressure_filter.get();
        }
    }
}

static void samplerTask(void* context) {
    (void)context;
    uint8_t temperature_history_divider = 0;

    while (true) {
        // Wait for timer tick (100ms).
        const uint32_t pending_ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!s_sampling_enabled) {
            continue;
        }

        const uint64_t sampler_timestamp_us = esp_timer_get_time();
        if (pending_ticks > 1) {
            s_missed_sampler_ticks += pending_ticks - 1;
        }
        const uint32_t acquisition_dt_us = s_last_sampler_timestamp_us == 0
            ? 0
            : saturatingDuration(sampler_timestamp_us - s_last_sampler_timestamp_us);
        s_last_sampler_timestamp_us = sampler_timestamp_us;
        s_acquisition_sequence++;

        if (s_pressure_available) {
            samplePressureOversampled();
        }

        // MAX chips are configured for automatic conversion with the 50Hz
        // rejection filter. At a ~10Hz read rate, a sample should be available.
        if (s_hx_available && rtd1.isSampleReady()) {
            const uint16_t raw = rtd1.readSample();
            s_hx_timestamp_us = esp_timer_get_time();
            s_hx_raw_code = raw;
            s_hx_valid = raw > 0 && raw < 0x7000;
            if (s_hx_valid) {
                s_hx_raw_temperature_c = calculateRtdTemperature(raw);
                s_hx_filter.add(raw);
                // auto unfiltered_temp = calculateRtdTemperature(raw);
                // if (unfiltered_temp > 200.0f) {
                //     Debug.printf("T GLITCH: %.1f %u\n", unfiltered_temp, raw);
                // }
                if (s_hx_filter.isReady()) {
                    s_hx_filtered_temperature_c =
                        calculateRtdTemperature(s_hx_filter.get());
                    s_hx_valid =
                        s_hx_filtered_temperature_c > RTD_MIN_TEMP &&
                        s_hx_filtered_temperature_c < RTD_MAX_TEMP;
                }
            }
            // Debug.printf("INVALID RTD1 RAW: 0x%x\n", raw);
        }

        // TODO: We probably need to synchronize this with LCD buffer updates.
        if (s_boiler_available && rtd2.isSampleReady()) {
            const uint16_t raw = rtd2.readSample();
            s_boiler_timestamp_us = esp_timer_get_time();
            s_boiler_raw_code = raw;
            s_boiler_valid = raw > 0 && raw < 0x7000;
            if (s_boiler_valid) {
                s_boiler_raw_temperature_c = calculateRtdTemperature(raw);
                s_boiler_filter.add(raw);
                // auto unfiltered_temp = calculateRtdTemperature(raw);
                // if (unfiltered_temp > 200.0f) {
                //     Debug.printf("T GLITCH: %.1f %u\n", unfiltered_temp, raw);
                // }
                if (s_boiler_filter.isReady()) {
                    s_boiler_filtered_temperature_c =
                        calculateRtdTemperature(s_boiler_filter.get());
                    s_boiler_valid =
                        s_boiler_filtered_temperature_c > RTD_MIN_TEMP &&
                        s_boiler_filtered_temperature_c < RTD_MAX_TEMP;
                }
            }
            // Debug.printf("INVALID RTD2 RAW: 0x%x\n", raw);
        }

        // Pulse windows are closed on the sampler tick, so their measured
        // duration records any misalignment or scheduling delay.
        const uint64_t flow_window_end_us = esp_timer_get_time();
        const PulseCounterApi::Window flow1 = PulseCounter1.snapshot(flow_window_end_us);
        const PulseCounterApi::Window flow2 = PulseCounter2.snapshot(flow_window_end_us);
        s_flow_valid = flow1.valid && flow2.valid;

        // Sliding-window smoothed rate (S35) -> the CONTROLLER-facing flow. The VOLUME integral
        // uses the exact raw edge counts (each edge = a fixed volume) so total volume is conserved
        // regardless of the rate smoothing.
        s_flow1_rate_ml_s = slidingFlowRate(
            s_flow1_edge_hist, s_flow1_dur_hist, s_flow_hist_pos, s_flow_hist_filled,
            flow1.raw_edge_count, flow1.window_duration_us, FLOW1_ML_PER_RAW_EDGE);
        s_flow2_rate_ml_s = slidingFlowRate(
            s_flow2_edge_hist, s_flow2_dur_hist, s_flow_hist_pos, s_flow_hist_filled,
            flow2.raw_edge_count, flow2.window_duration_us, FLOW2_ML_PER_RAW_EDGE);
        if (++s_flow_hist_pos >= FLOW_SLIDING_WINDOWS) { s_flow_hist_pos = 0; s_flow_hist_filled = true; }

        const float flow1_vol = static_cast<float>(flow1.raw_edge_count) * FLOW1_ML_PER_RAW_EDGE;
        const float flow2_vol = static_cast<float>(flow2.raw_edge_count) * FLOW2_ML_PER_RAW_EDGE;
        portENTER_CRITICAL(&s_volumeMux);
        s_flow1_total_ml += flow1_vol;
        s_flow2_total_ml += flow2_vol;
        s_total_flow_volume_ml += flow1_vol;
        const float net_vol = flow1_vol - flow2_vol;
        s_net_flow_volume_ml += (net_vol > 0.0f ? net_vol : 0.0f);
        portEXIT_CRITICAL(&s_volumeMux);
        // Use the raw unfiltered per-window value for isFlowing to avoid introducing delay.
        s_is_flowing =
            (flow1.raw_edge_frequency_hz * FLOW1_ML_PER_RAW_EDGE) > 0.625f;

        // 100ms per tick.
        pressureSamples.add(s_pressure_filtered_bar);
        flowSamples.add(s_flow1_rate_ml_s);
        // 1 sec per history tick.
        if (++temperature_history_divider >= 10) {
            temperature_history_divider = 0;
            if (s_hx_filter.isReady()) {
                temperatureSamples.add(s_hx_filtered_temperature_c);
            }
            if (s_boiler_filter.isReady()) {
                temperatureSamples2.add(s_boiler_filtered_temperature_c);
            }
        }

#if CONFIG_ENABLE_CONTROL_API
        Telemetry::Sample telemetry_snapshot;
        populateTelemetrySnapshot(
            telemetry_snapshot,
            sampler_timestamp_us,
            acquisition_dt_us);
        // Publish the current sensor tick with the latest completed control/output
        // observations, then trigger control for this acquisition.
        Telemetry::publishSampleTick(telemetry_snapshot, flow1, flow2);
#endif

        // Trigger next tick of the brew control loop.
        BrewControl::notifyTick();
    }
}

static bool initPressure() {
    Debug.println("Initialize pressure transducer");
    if (!pressure.begin()) {
        Debug.println("ERROR: No response from pressure transducer");
        return false;
    }
    return true;
}

static bool initTemperature(Adafruit_MAX31865& rtd) {
    pinMode(MAX_RDY, INPUT);
    pinMode(MAX1_CS, OUTPUT);
    pinMode(MAX2_CS, OUTPUT);

    rtd.begin(MAX31865_3WIRE);
    rtd.enableBias(true);
    rtd.enable50Hz(true);

    const uint8_t config = rtd.readRegister8(MAX31865_CONFIG_REG);
    Debug.print("MAX cfg=");
    Debug.println(config, HEX);
    if (config == 0xFF || config == 0x00) {
        Debug.println("ERROR: MAX31865 not detected");
        return false;
    }

    rtd.readRTD();
    const uint8_t fault = rtd.readFault();
    if (fault != 0) {
        Debug.print("ERROR: MAX31865 fault 0x");
        Debug.println(fault, HEX);
        // MAX31865_FAULT_RTDINLOW likely means there is a short to ground.
        return false;
    }

    rtd.autoConvert(true);
    // Wait for a sample to come in.
    const uint32_t started_ms = millis();
    while ((millis() - started_ms) < 1000 && !rtd.isSampleReady()) {
        taskYIELD();
    }

    const bool initialized = rtd.isSampleReady() && rtd.readSample() != 0;
    if (!initialized) {
        Debug.println("ERROR: MAX31865 not ready");
        // A zero sample means the module is not responding with valid data.
    }
    digitalWrite(MAX1_CS, HIGH);
    digitalWrite(MAX2_CS, HIGH);
    return initialized;
}

static bool initFlow() {
    Debug.println("Initialize pulse counters");
    // Flow meters are open-collector/Hall types; enable pull-ups so idle sits
    // high and each blade passing produces a clean falling/rising edge.
    pinMode(FLOW1_PULSE_PIN, INPUT_PULLUP);
    pinMode(FLOW2_PULSE_PIN, INPUT_PULLUP);
    return true;
}

bool initialize() {
    Debug.println("Initialize sensor sampler");

    // RTD1 probe for the heat-exchanger loop.
    Debug.println("Initialize MAX31865 #1 (RTD1 / HX)");
    s_hx_available = initTemperature(rtd1);

    // RTD2 probe for the steam boiler.
    Debug.println("Initialize MAX31865 #2 (RTD2 / steam boiler)");
    s_boiler_available = initTemperature(rtd2);

    s_pressure_available = initPressure();
    s_flow_available = initFlow();

    if (!s_hx_available) Debug.println("ERROR: RTD1 / HX sensor not available");
    if (!s_boiler_available) Debug.println("ERROR: RTD2 / boiler sensor not available");
    if (!s_pressure_available) Debug.println("ERROR: Pressure sensor not available");
    if (!s_flow_available) Debug.println("ERROR: Flow sensors not available");

    // This task must be high priority to maintain sampling intervals.
    xTaskCreatePinnedToCore(
        samplerTask,
        "Sensors",
        3 * 1024,
        nullptr,
        TASK_PRIORITY_SENSOR_SAMPLER,
        &s_sampler_task,
        CORE1);

    // Timer to trigger the sampling task.
    s_timer = xTimerCreate(
        "SensorSamplerT",
        pdMS_TO_TICKS(SAMPLE_RATE_MS),
        pdTRUE,
        nullptr,
        onSamplerTimer);
    if (s_timer == nullptr) {
        Debug.println("ERROR: Could not allocate SensorSamplerT timer");
        return false;
    }

    return s_hx_available && s_boiler_available &&
        s_pressure_available && s_flow_available;
}

void start() {
    Debug.println("Start sensor sampler");

    if (s_hx_available) rtd1.autoConvert(true);
    if (s_boiler_available) rtd2.autoConvert(true);
    if (s_pressure_available) pressure.startSample();
    if (s_flow_available) {
        s_flow_available =
            PulseCounter1.begin(FLOW1_PULSE_PIN, SAMPLE_RATE_MS) &&
            PulseCounter2.begin(FLOW2_PULSE_PIN, SAMPLE_RATE_MS);
    }

    s_last_sampler_timestamp_us = 0;
    s_sampling_enabled = true;
    xTimerStart(s_timer, 0);
}

void stop() {
    Debug.println("Stop sensor sampler");
    xTimerStop(s_timer, 0);
    s_sampling_enabled = false;

    if (s_hx_available) rtd1.autoConvert(false);
    if (s_boiler_available) rtd2.autoConvert(false);

    s_pressure_valid = false;
    s_hx_valid = false;
    s_boiler_valid = false;
    s_flow_valid = false;
    s_pressure_filter.reset();
    s_hx_filter.reset();
    s_boiler_filter.reset();
}

void process() {}

float getHxTemperature() {
    return s_hx_filtered_temperature_c;
}

float getBoilerTemperature() {
    return s_boiler_filtered_temperature_c;
}

bool isTemperatureStabilized() {
    return s_hx_filtered_temperature_c >= PREHEAT_TEMPERATURE_C;
}

float getEstimatedGroupheadTemperature() {
    if (!s_hx_valid) {
        return 0.0f;
    }

    const float temperature = s_hx_filtered_temperature_c;
    if (temperature < 90.0f) {
        // Correction doesn't work in this range;
        // switch to approximate linear correction.
        return temperature * 0.8008f;
    }
    // Polynomial correction based on real measurements between the boiler and
    // grouphead temperature. Real temperatures fluctuate a lot, so this is
    // only an approximation.
    // Previous fit: (t*t*0.0921f) - (t*21.614f) + 1363.7f
    // Spreadsheet fit: =(D40*D40*0.0163)-(D40*3.2351)+250
    return (temperature * temperature * 0.0163f) -
        (temperature * 3.2351f) + 250.0f;
}

float getPressure() {
    return s_pressure_filtered_bar;
}

float getPressureUnfiltered() {
    return s_pressure_raw_absolute_bar;
}

float getFlowRate() {
    return s_flow1_rate_ml_s;
}

float getFlow2Rate() {
    return s_flow2_rate_ml_s;
}

float getTotalFlowVolume() {
    portENTER_CRITICAL(&s_volumeMux);
    const float volume = s_net_flow_volume_ml;
    portEXIT_CRITICAL(&s_volumeMux);
    return volume;
}

float getNetGroupVolume() {
    return getTotalFlowVolume();
}

void resetFlowCounter() {
    portENTER_CRITICAL(&s_volumeMux);
    s_flow1_total_ml = 0.0f;
    s_flow2_total_ml = 0.0f;
    s_total_flow_volume_ml = 0.0f;
    s_net_flow_volume_ml = 0.0f;
    portEXIT_CRITICAL(&s_volumeMux);
}

void resetFlowRateHistory() {
    // Clear the controller-facing sliding-rate history. Call ONLY at brew START (not the mid-brew
    // preinfuse/brew volume split): otherwise a new shot inherits the previous shot's ~500 ms flow
    // window, biasing the handoff conductance/integrator seed and the early online C/G estimate.
    // (Control-loop FW audit 2026-08-28.)
    for (size_t i = 0; i < FLOW_SLIDING_WINDOWS; i++) {
        s_flow1_edge_hist[i] = 0; s_flow1_dur_hist[i] = 0;
        s_flow2_edge_hist[i] = 0; s_flow2_dur_hist[i] = 0;
    }
    s_flow_hist_pos = 0;
    s_flow_hist_filled = false;
}

bool isHxTemperatureValid() {
    return s_hx_valid && s_hx_filter.isReady();
}

bool isBoilerTemperatureValid() {
    return s_boiler_valid && s_boiler_filter.isReady();
}

bool isPressureValid() {
    return s_pressure_valid && s_pressure_filter.isReady();
}

bool isFlowRateValid() {
    return s_flow_valid;
}

bool isFlowing() {
    return s_is_flowing;
}

} // namespace SensorSampler
