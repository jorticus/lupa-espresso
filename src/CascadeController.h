#pragma once
/** 
 * NOTE: This was built and optimized by Copilot for my specific hardware - 
 * you will need to re-run optimization for different hardware 
 * */

#include <math.h>
#include <stdint.h>

/// @brief Estimator-OUT 2-DOF flow-primary cascade pressure/flow controller (pure math, no
/// Arduino/RTOS deps). This is the sole BrewControl regulation implementation.
///
/// The estimator observes compliance and conductance but never schedules feedback gains.
/// The pressure reference is governed independently of measured pressure, while the inner loop
/// regulates mean flow and applies the pump map and pressure ceiling.
class CascadeController {
public:
    struct Parameters {
        /// Outer-pressure proportional gain on deadbanded reference error, (mL/s)/bar.
        float kp_o = 0.75f;
        /// Outer-pressure integral gain; accumulated in the flow domain, (mL/s)/(bar*s).
        float ki_o = 0.40f;
        /// Maximum outer-loop flow request and anti-windup bound, mL/s.
        float q_max = 6.5f;
        /// Pressure error ignored by the PI loop; set near the measured noise floor, bar.
        float p_deadband = 0.06f;
        /// Maximum rate of change of the inner flow setpoint, mL/s/s.
        float q_slew = 6.0f;
        /// Maximum upward feasible-reference velocity, bar/s.
        float ref_rise = 4.0f;
        /// Maximum downward feasible-reference velocity, bar/s.
        float ref_fall = 1.2f;
        /// Exponential approach time constant for command-to-feasible-reference tracking, s.
        float ref_tc = 0.80f;
        /// Reference-to-measured pressure gap that activates approach anti-windup, bar.
        float approach_gap = 1.5f;
        /// Temporary outer-integrator magnitude bound during a large approach gap, mL/s.
        float approach_iclamp = 1.2f;
        /// Maximum continuous time the approach integrator clamp may remain active, s.
        float approach_max_s = 4.0f;
        /// Flow ceiling while the air-to-water preinfusion regime is active, mL/s.
        float preinfuse_q = 3.0f;
        /// Fraction of command pressure that releases the preinfusion cap one-way.
        float preinfuse_exit_frac = 0.8f;
        /// Hard timeout that releases the preinfusion cap even for a weak/coarse puck, s.
        float preinfuse_max_s = 12.0f;
        /// Flow-mode pressure margin below the ceiling where continuous reduction starts, bar.
        float lim_margin = 0.6f;
        /// Flow reduction per bar beyond the pressure-ceiling margin, (mL/s)/bar.
        float lim_gain = 2.5f;
        /// Initial delivered-flow / nominal-pump-flow authority estimate, dimensionless.
        float k_hat0 = 0.7f;
        /// Minimum admissible pump-authority estimate, dimensionless.
        float k_min = 0.35f;
        /// Maximum admissible pump-authority estimate, dimensionless.
        float k_max = 1.05f;
        /// Time constant for slow pump-authority adaptation, s.
        float k_tc = 3.0f;
        /// Minimum previous duty eligible for pump-authority estimation, normalized.
        float k_duty_gate = 0.3f;
        /// Initial hydraulic compliance estimate C_hat, mL/bar.
        float c0 = 0.3f;
        /// Initial puck conductance estimate G_hat, mL/s/bar.
        float g0 = 0.1f;
        /// EMA time constant used to learn C_hat and G_hat, s.
        float ema_tc = 2.5f;
        /// Minimum positive pressure derivative required to learn compliance, bar/s.
        float c_gate = 0.3f;
        /// Minimum admissible hydraulic compliance estimate, mL/bar.
        float cmin = 0.15f;
        /// Maximum admissible hydraulic compliance estimate, mL/bar.
        float cmax = 10.0f;
        /// Minimum admissible puck conductance estimate, mL/s/bar.
        float gmin = 0.02f;
        /// Maximum admissible puck conductance estimate, mL/s/bar.
        float gmax = 1.0f;
        /// Maximum absolute pressure derivative allowed for conductance learning, bar/s.
        float g_gate_dpdt = 0.15f;
        /// Minimum pressure required for conductance learning, bar.
        float g_gate_p = 0.5f;
        /// Minimum measured input flow required for estimator updates, mL/s.
        float q_gate = 0.5f;
        /// Minimum net flow (input flow minus G_hat*pressure) required for C_hat learning, mL/s.
        float qnet_gate = 0.1f;
        /// Pressure median window length; values above 8 are clamped by the implementation, samples.
        int p_med_n = 4;
        /// Fraction of estimator feed-forward trusted by the outer flow command, 0..1.
        float ff_gain = 0.12f;
        /// Optional fraction cut from sustaining flow during detected channeling; zero disables it.
        float chan_backoff_frac = 0.0f;
        /// Debounced channel-score threshold that enables optional flow backoff, score ticks.
        int chan_persist_gate = 8;
        /// Ratio of G_hat to its slow baseline that counts as sustained channeling.
        float chan_ratio = 1.6f;
        /// Minimum flow ceiling retained while channeling backoff is active, mL/s.
        float q_ceiling_backoff_min = 1.8f;
    };

    CascadeController() = default;

    explicit CascadeController(const Parameters& p)
        : kp_o(p.kp_o), ki_o(p.ki_o), q_max(p.q_max), p_deadband(p.p_deadband),
          q_slew(p.q_slew), ref_rise(p.ref_rise), ref_fall(p.ref_fall), ref_tc(p.ref_tc),
          approach_gap(p.approach_gap), approach_iclamp(p.approach_iclamp),
          approach_max_s(p.approach_max_s), preinfuse_q(p.preinfuse_q),
          preinfuse_exit_frac(p.preinfuse_exit_frac), preinfuse_max_s(p.preinfuse_max_s),
          lim_margin(p.lim_margin), lim_gain(p.lim_gain), k_hat0(p.k_hat0), k_min(p.k_min),
          k_max(p.k_max), k_tc(p.k_tc), k_duty_gate(p.k_duty_gate), c0(p.c0), g0(p.g0),
          ema_tc(p.ema_tc), c_gate(p.c_gate), cmin(p.cmin), cmax(p.cmax), gmin(p.gmin),
          gmax(p.gmax), g_gate_dpdt(p.g_gate_dpdt), g_gate_p(p.g_gate_p), q_gate(p.q_gate),
          qnet_gate(p.qnet_gate), p_med_n(p.p_med_n), ff_gain(p.ff_gain),
          chan_backoff_frac(p.chan_backoff_frac), chan_persist_gate(p.chan_persist_gate),
          chan_ratio(p.chan_ratio), q_ceiling_backoff_min(p.q_ceiling_backoff_min)
    {}

    static constexpr float QMAX_A = 5.02f;  ///< pump-flow gain, (mL/s)/duty
    static constexpr float QMAX_B = 1.64f;  ///< zero-crossing pump-flow intercept, mL/s
    static constexpr float QCAP_ZERO_BAR_FLOW = 7.26f;  ///< pump droop intercept, mL/s
    static constexpr float QCAP_PRESSURE_SLOPE = 0.31f; ///< droop per bar, (mL/s)/bar
    static constexpr float QCAP_REFERENCE_PRESSURE = 1.9f; ///< intercept reference, bar
    static constexpr float DEFAULT_INITIAL_PRESSURE = 0.1f; ///< reset reference, bar

    static float pumpFlow(float duty, float pressure) {
        if (duty <= 0.0f) {
            return 0.0f;
        }

        const float requested_flow_ml_s =
            QMAX_A * duty + QMAX_B;
        const float maximum_flow_ml_s = qcap(pressure);
        const float flow_ml_s =
            fminf(requested_flow_ml_s, maximum_flow_ml_s);

        return flow_ml_s > 0.0f ? flow_ml_s : 0.0f;
    }

    static float invPumpMap(float flow, float pressure) {
        if (flow <= 0.0f) {
            return 0.0f;
        }

        const float deliverable_flow_ml_s =
            fminf(flow, qcap(pressure));
        const float duty =
            (deliverable_flow_ml_s - QMAX_B) / QMAX_A;

        return clampf(duty, 0.0f, 1.0f);
    }

private:
    // Structural controller constants: these encode sensor/model validity and
    // transition semantics, rather than runtime tuning knobs.
    static constexpr float MIN_CONTROL_DT_S = 1e-4f; ///< guard against zero/near-zero divisions
    static constexpr float MAX_CONTROL_DT_S = 0.5f; ///< bound delayed/coalesced control ticks
    static constexpr float PREINFUSION_COMMAND_FLOOR_BAR = 1.0f; ///< below this, timeout alone releases the cap
    static constexpr float HANDOFF_CONDUCTANCE_PRESSURE_BAR = 1.0f; ///< minimum pressure to seed G_hat
    static constexpr float HANDOFF_CONDUCTANCE_FLOW_ML_S = 0.5f; ///< minimum flow to seed G_hat
    static constexpr float AUTHORITY_MIN_NOMINAL_FLOW_ML_S = 1.5f; ///< avoid low-signal k_hat ratios
    static constexpr float AUTHORITY_MIN_MEASURED_FLOW_ML_S = 0.3f; ///< minimum measured flow for k_hat
    static constexpr float AUTHORITY_MIN_PRESSURE_BAR = 1.0f; ///< minimum pressure for k_hat
    static constexpr float AUTHORITY_DIVISOR_FLOOR = 0.2f; ///< prevent division by a near-zero k_hat
    static constexpr float FLOW_FAULT_LOW_ML_S = 0.2f; ///< near-zero flow treated as dropout while active
    static constexpr float FLOW_FAULT_ACTIVE_DUTY = 0.4f; ///< duty that makes low flow implausible
    static constexpr float FLOW_FAULT_FULL_DUTY_RATIO = 1.4f; ///< upper bound versus full-duty pump flow
    static constexpr float FLOW_FAULT_OFFSET_ML_S = 1.0f; ///< noise allowance for high-flow rejection
    static constexpr float CHANNEL_BASELINE_TC_S = 8.0f; ///< slow G_hat baseline for channel detection
    static constexpr float CHANNEL_MIN_PRESSURE_BAR = 3.0f; ///< minimum pressure for sustained channel backoff
    static constexpr float CHANNEL_MIN_BASE_CONDUCTANCE = 0.02f; ///< reject near-zero baseline ratios
    static constexpr int CHANNEL_PERSIST_INCREMENT = 2; ///< score added per sustained channel tick
    static constexpr int CHANNEL_PERSIST_HEADROOM = 6; ///< bounded score above the engage threshold
    static constexpr float CHANNEL_FLOW_FACTOR = 1.8f; ///< transient channel flow / expected-flow ratio
    static constexpr float CHANNEL_FLOW_OFFSET_ML_S = 1.0f; ///< tolerance on expected channel flow
    static constexpr float CHANNEL_OBSERVER_MIN_PRESSURE_BAR = 2.0f; ///< minimum pressure for observer flag
    static constexpr int PRESSURE_MEDIAN_MAX_SAMPLES = 8; ///< fixed pressure history capacity
    static constexpr float CONDITION_NO_PUCK_DUTY = 0.6f; ///< no-puck active-duty threshold
    static constexpr float CONDITION_NO_PUCK_FLOW_ML_S = 4.0f; ///< no-puck high-flow threshold
    static constexpr float CONDITION_NO_PUCK_PRESSURE_BAR = 2.5f; ///< no-puck pressure ceiling
    static constexpr float CONDITION_BLOCKED_PRESSURE_BAR = 9.9f; ///< blocked-path pressure threshold
    static constexpr float CONDITION_BLOCKED_FLOW_ML_S = 1.5f; ///< blocked-path flow ceiling

    // Production tuning parameters. Construct with Parameters to customize host/sim instances.
    // Outer pressure 2-DOF controller
    float kp_o = 0.75f;        ///< outer proportional gain, (mL/s)/bar
    float ki_o = 0.40f;        ///< outer integral gain, (mL/s)/bar/s
    float q_max = 6.5f;        ///< flow setpoint clamp, mL/s
    float p_deadband = 0.06f;  ///< pressure deadband (~ measurement sigma), bar
    float q_slew = 6.0f;       ///< flow setpoint slew limit, mL/s per s
    float ref_rise = 4.0f;     ///< reference rise-rate cap, bar/s
    float ref_fall = 1.2f;     ///< reference fall-rate cap, bar/s
    float ref_tc = 0.80f;      ///< reference approach time constant, s

    // Approach anti-windup: clamp the integrator to approach_iclamp while (ref-pm) exceeds
    //     approach_gap, but only for the first approach_max_s of a continuous gap (no slow-puck latch) ---
    float approach_gap = 1.5f;
    float approach_iclamp = 1.2f;
    float approach_max_s = 4.0f;

    // Flow-limited preinfusion: until pressure is established (water-full), cap the flow
    //     setpoint to preinfuse_q so an air->water compliance collapse cannot slam P past the command
    //     to the OPV (observed on supervised shot #2: peak 11.19). Releases ONE-WAY when measured P
    //     first reaches preinfuse_exit_frac*command -> full authority, never re-engages in a shot
    //     (cannot latch a hold).
    float preinfuse_q = 3.0f;
    float preinfuse_exit_frac = 0.8f;

    // Release the preinfusion cap after preinfuse_max_s regardless of pressure -- a weak/coarse puck
    // may NEVER reach exit_frac*cmd at the capped flow, so without this the cap sticks on and starves
    // the loop of authority (observed on supervised shot #5: flow pinned ~3 mL/s, P stuck ~5 bar).
    float preinfuse_max_s = 12.0f;

    // --- pressure limiting (continuous, hysteretic; flow-led frames) ---
    float lim_margin = 0.6f;   ///< begin cutting flow this far below the ceiling, bar
    float lim_gain = 2.5f;     ///< flow reduction per bar over (ceiling - lim_margin), (mL/s)/bar

    // --- inner flow: slow pump-authority trim ---
    float k_hat0 = 0.7f, k_min = 0.35f, k_max = 1.05f, k_tc = 3.0f, k_duty_gate = 0.3f;

    // --- estimator (FF + observer only) ---
    float c0 = 0.3f, g0 = 0.1f, ema_tc = 2.5f, c_gate = 0.3f, cmin = 0.15f, cmax = 10.0f;
    float gmin = 0.02f, gmax = 1.0f, g_gate_dpdt = 0.15f, g_gate_p = 0.5f, q_gate = 0.5f, qnet_gate = 0.1f;

    // --- pressure median window + FF authority ---
    int   p_med_n = 4;
    float ff_gain = 0.12f;

    // --- channeling backoff (optional, DEFAULT OFF): on a SUSTAINED conductance rise (G_hat climbing
    //     well above its slow baseline = the puck loosening/channeling), gently CAP the flow to let the
    //     puck reseal. Safe by construction -- it only REDUCES the flow limit (never the reference, so
    //     is bounded (chan_backoff_frac), floored at the min stable continuous flow, and
    //     releases when G_hat falls back. Default chan_backoff_frac=0 (inert): a control action + taste
    //     choice -> enable it supervised. Mirror of sim/cascade_controller_ref.py. ---
    float chan_backoff_frac = 0.0f;    ///< 0 = off; fraction to cut the sustaining flow when channeling
    int   chan_persist_gate = 8;       ///< ticks of sustained channel before the backoff engages
    float chan_ratio = 1.6f;           ///< G_hat > chan_ratio*G_base counts as channeling
    float q_ceiling_backoff_min = 1.8f;///< never back off below the min stable continuous flow, mL/s

public:
    void reset(float p0 = DEFAULT_INITIAL_PRESSURE) {
        m_C = c0;
        m_G = g0;
        m_prevP = 0.0f;
        m_havePrev = false;
        m_channeling = false;

        m_r = p0;
        m_integ_o = 0.0f;
        m_q_sp = 0.0f;

        m_k_hat = k_hat0;
        m_last_duty = 0.0f;
        m_last_qmeas = 0.0f;

        m_preinf_active = true;
        m_preinf_t = 0.0f;
        m_approach_t = 0.0f;

        m_G_base = g0;
        m_chan_persist = 0;
        m_chan_backoff_active = false;

        m_pcount = 0;
    }

    /// @brief Bumpless transfer from open-loop FILL into the closed loop.
    void handoff(float p_meas, float duty_now, float q_in_now) {
        m_r = p_meas;
        m_prevP = p_meas;
        m_havePrev = true;

        if (p_meas > HANDOFF_CONDUCTANCE_PRESSURE_BAR &&
            q_in_now > HANDOFF_CONDUCTANCE_FLOW_ML_S) {
            m_G = clampf(q_in_now / p_meas, gmin, gmax);
        }

        m_q_sp = clampf(q_in_now, 0.0f, q_max);
        m_integ_o = 0.0f;
        m_last_duty = duty_now;

        const float nominal_flow_ml_s =
            pumpFlow(duty_now, p_meas);
        if (nominal_flow_ml_s > AUTHORITY_MIN_NOMINAL_FLOW_ML_S &&
            q_in_now > AUTHORITY_MIN_MEASURED_FLOW_ML_S &&
            duty_now >= k_duty_gate) {
            m_k_hat = clampf(
                q_in_now / nominal_flow_ml_s,
                k_min,
                k_max);
        }

        m_pcount = 1;
        m_pbuf[0] = p_meas;
    }

    /// @brief Re-engage the one-way flow-limited preinfusion rise. Called by the PROFILE SEQUENCER
    /// (BrewControl processDynamic, which knows the stage semantics) on a large upward
    /// SetPressure STEP -- e.g. Bloom's post-soak re-pressurization into a now-stiff water-full puck --
    /// so the pump ramps pressure up gently instead of slamming past the OPV. Pure sequencing hook: it
    /// only re-arms the EXISTING (validated) preinfusion cap; NO estimator coupling, no tick() math
    /// change. Releases one-way like the shot-start preinfusion (on P>=exit_frac*cmd or timeout).
    void armPreinfusion() {
        m_preinf_active = true;
        m_preinf_t = 0.0f;
    }

    /// @brief Cancel the flow-limited preinfusion cap. Called after an open-loop 100%-duty FILL/CHARGE
    /// that already pressurized the system (BrewControl): the charge did the gentle-fill job, so the
    /// cascade regulates at full authority (the low-flow cap would only starve a permeable puck the
    /// FILL could not push past exit_frac*cmd). Pure sequencing hook; no controller-math change.
    void disarmPreinfusion() {
        m_preinf_active = false;
    }

    /// @brief PRESSURE-target tick: outer 2-DOF -> inner flow. Returns duty [0,1].
    float tick(float p_cmd, float p_meas, float q_meas, float dt) {
        dt = clampDt(dt);

        // 1. Filter the measurement and update observer-only C_hat/G_hat.
        const float pressure_bar = pmedian(p_meas);
        updateEstimator(pressure_bar, q_meas, dt);

        // 2. Generate a feasible reference from the command, never from the plant.
        const float reference_rate_bar_s =
            advanceRef(p_cmd, dt);

        // 3. Apply the one-way preinfusion cap and optional channel backoff.
        updatePreinfusionState(p_cmd, pressure_bar, dt);
        const float flow_limit_ml_s =
            channelAdjustedFlowLimit(pressure_bar, dt);

        // 4. Form the 2-DOF outer-loop flow command.
        const float feed_forward_ml_s =
            ff_gain * (
                m_G * m_r +
                m_C * fmaxf(reference_rate_bar_s, 0.0f));
        const float pressure_error_bar =
            m_r - pressure_bar;
        const float deadbanded_error_bar =
            deadbandError(pressure_error_bar);

        const float unclamped_flow_ml_s =
            feed_forward_ml_s +
            kp_o * deadbanded_error_bar +
            m_integ_o;
        const float target_flow_ml_s = clampf(
            unclamped_flow_ml_s,
            0.0f,
            flow_limit_ml_s);

        advanceFlowSetpoint(target_flow_ml_s, dt);

        // 5. Back-calculate the PI integral around clamp and slew saturation.
        m_integ_o += (
            ki_o * deadbanded_error_bar +
            (m_q_sp - unclamped_flow_ml_s)
        ) * dt;
        m_integ_o = clampf(m_integ_o, -q_max, q_max);

        // 6. Limit only the un-actionable portion of a brief large-gap approach.
        applyApproachAntiWindup(pressure_bar, dt);

        return innerFlow(
            m_q_sp,
            q_meas,
            pressure_bar,
            dt);
    }

    /// @brief FLOW-target tick: flow-led frame + continuous pressure ceiling. Returns duty [0,1].
    float tickFlow(float q_cmd, float p_meas, float q_meas, float p_ceiling, float dt) {
        dt = clampDt(dt);

        const float pressure_bar = pmedian(p_meas);
        updateEstimator(pressure_bar, q_meas, dt);

        // A flow segment interrupts any continuous pressure approach. Track the
        // live pressure as the reference so the next pressure tick is bumpless.
        m_approach_t = 0.0f;
        m_r = pressure_bar;

        const float bounded_command_ml_s =
            clampf(q_cmd, 0.0f, q_max);
        const float ceiling_excess_bar =
            pressure_bar - (p_ceiling - lim_margin);
        float target_flow_ml_s = bounded_command_ml_s;

        if (ceiling_excess_bar > 0.0f) {
            target_flow_ml_s = fmaxf(
                0.0f,
                bounded_command_ml_s -
                    lim_gain * ceiling_excess_bar);
        }

        advanceFlowSetpoint(target_flow_ml_s, dt);

        // Preserve pressure-loop state consistent with the standing flow target.
        m_integ_o = clampf(
            m_q_sp - ff_gain * m_G * m_r,
            -q_max,
            q_max);

        return innerFlow(
            m_q_sp,
            q_meas,
            pressure_bar,
            dt);
    }

    // ---------- diagnostics parity (BrewControl telemetry) ----------
    float complianceEstimate() const {
        return m_C;
    }

    float conductanceEstimate() const {
        return m_G;
    }

    float conductanceFeedforward() const {
        // Report the same conductance that feed-forward actually uses.
        return m_G;
    }

    float integrator() const {
        return m_integ_o;
    }

    float feasibleReference() const {
        return m_r;
    }

    float flowSetpoint() const {
        return m_q_sp;
    }

    bool channelingFlag() const {
        return m_channeling;
    }

    /// @brief Abnormal-condition monitor (pure OBSERVER: classifies the shot state, NO control action --
    /// BrewControl/telemetry may debounce + display it). 0 NORMAL, 1 NO_PUCK (pumping hard, flowing, no
    /// pressure), 2 BLOCKED/TOO_TIGHT (near OPV at negligible flow), 3 CHANNELING/LOOSE (flow >> G*P).
    enum Condition : uint8_t { CondNormal = 0, CondNoPuck = 1, CondBlocked = 2, CondChanneling = 3 };
    uint8_t conditionCode() const {
        const float pressure_bar =
            m_havePrev ? m_prevP : 0.0f;
        const float flow_ml_s = m_last_qmeas;

        const bool pumping_without_pressure =
            m_last_duty > CONDITION_NO_PUCK_DUTY &&
            flow_ml_s > CONDITION_NO_PUCK_FLOW_ML_S &&
            pressure_bar < CONDITION_NO_PUCK_PRESSURE_BAR;
        if (pumping_without_pressure) {
            return CondNoPuck;
        }

        const bool pressurized_without_flow =
            pressure_bar > CONDITION_BLOCKED_PRESSURE_BAR &&
            flow_ml_s < CONDITION_BLOCKED_FLOW_ML_S;
        if (pressurized_without_flow) {
            return CondBlocked;
        }

        if (m_channeling) {
            return CondChanneling;
        }

        return CondNormal;
    }

private:
    float m_C = 0.3f;
    float m_G = 0.1f;
    float m_prevP = 0.0f;
    float m_r = 0.1f;
    float m_integ_o = 0.0f;
    float m_q_sp = 0.0f;
    float m_k_hat = 0.7f;
    float m_last_duty = 0.0f;
    float m_last_qmeas = 0.0f;
    bool m_havePrev = false;
    bool m_channeling = false;
    bool m_preinf_active = true;
    float m_preinf_t = 0.0f;
    float m_approach_t = 0.0f;
    float m_G_base = 0.1f;
    int m_chan_persist = 0;
    bool m_chan_backoff_active = false;
    float m_pbuf[PRESSURE_MEDIAN_MAX_SAMPLES] = {0.0f};
    int m_pcount = 0;

    static float clampDt(float dt_s) {
        if (dt_s < MIN_CONTROL_DT_S) {
            return MIN_CONTROL_DT_S;
        }
        if (dt_s > MAX_CONTROL_DT_S) {
            return MAX_CONTROL_DT_S;
        }
        return dt_s;
    }

    float deadbandError(float pressure_error_bar) const {
        if (fabsf(pressure_error_bar) < p_deadband) {
            return 0.0f;
        }
        return pressure_error_bar -
            copysignf(p_deadband, pressure_error_bar);
    }

    void updatePreinfusionState(
        float pressure_command_bar,
        float pressure_bar,
        float dt_s) {
        if (!m_preinf_active) {
            return;
        }

        m_preinf_t += dt_s;
        const bool pressure_has_established =
            pressure_command_bar > PREINFUSION_COMMAND_FLOOR_BAR &&
            pressure_bar >=
                preinfuse_exit_frac * pressure_command_bar;
        const bool timeout_has_elapsed =
            m_preinf_t >= preinfuse_max_s;

        if (pressure_has_established || timeout_has_elapsed) {
            m_preinf_active = false;
        }
    }

    float channelAdjustedFlowLimit(
        float pressure_bar,
        float dt_s) {
        float flow_limit_ml_s =
            m_preinf_active ? preinfuse_q : q_max;

        const float baseline_alpha =
            1.0f -
            expf(-dt_s / CHANNEL_BASELINE_TC_S);
        m_G_base +=
            baseline_alpha * (m_G - m_G_base);

        const bool sustained_channel =
            pressure_bar > CHANNEL_MIN_PRESSURE_BAR &&
            m_G > chan_ratio * m_G_base &&
            m_G_base > CHANNEL_MIN_BASE_CONDUCTANCE;

        if (sustained_channel) {
            const int next_score =
                m_chan_persist + CHANNEL_PERSIST_INCREMENT;
            const int maximum_score =
                chan_persist_gate + CHANNEL_PERSIST_HEADROOM;
            m_chan_persist =
                next_score < maximum_score
                    ? next_score
                    : maximum_score;
        } else if (m_chan_persist > 0) {
            m_chan_persist--;
        }

        m_chan_backoff_active =
            chan_backoff_frac > 0.0f &&
            m_chan_persist >= chan_persist_gate;

        if (m_chan_backoff_active) {
            const float backoff_flow_limit_ml_s =
                (1.0f - chan_backoff_frac) * m_G_base * m_r;
            const float bounded_backoff_limit_ml_s =
                fmaxf(
                    q_ceiling_backoff_min,
                    backoff_flow_limit_ml_s);
            flow_limit_ml_s =
                fminf(
                    flow_limit_ml_s,
                    bounded_backoff_limit_ml_s);
        }

        return flow_limit_ml_s;
    }

    void advanceFlowSetpoint(
        float target_flow_ml_s,
        float dt_s) {
        const float requested_change_ml_s =
            target_flow_ml_s - m_q_sp;
        const float maximum_change_ml_s =
            q_slew * dt_s;
        const float applied_change_ml_s = clampf(
            requested_change_ml_s,
            -maximum_change_ml_s,
            maximum_change_ml_s);

        m_q_sp += applied_change_ml_s;
    }

    void applyApproachAntiWindup(
        float pressure_bar,
        float dt_s) {
        if (m_r - pressure_bar <= approach_gap) {
            m_approach_t = 0.0f;
            return;
        }

        m_approach_t += dt_s;
        if (m_approach_t <= approach_max_s) {
            m_integ_o = clampf(
                m_integ_o,
                -approach_iclamp,
                approach_iclamp);
        }
    }

    // Estimator inputs feed observation/FF only; they never schedule controller gains.
    void updateEstimator(float pressure_bar, float flow_ml_s, float dt_s) {
        const float ema_alpha = 1.0f - expf(-dt_s / ema_tc);

        // Pressure derivative is valid after the second median sample. On the first
        // sample, zero derivative still permits the quasi-steady G_hat observation.
        float pressure_rate_bar_s = 0.0f;
        if (m_havePrev) {
            pressure_rate_bar_s =
                (pressure_bar - m_prevP) / dt_s;
        } else {
            m_havePrev = true;
        }
        m_prevP = pressure_bar;

        // 1. Reject implausible flow before it can poison either estimator or
        //    the pump-authority model.
        if (!isFlowMeasurementFault(flow_ml_s, pressure_bar)) {
            const bool flow_is_measureable = flow_ml_s > q_gate;

            // 2. At quasi-steady pressure, input-flow / pressure estimates
            //    conductance. These gates exclude idle and transient samples.
            const bool pressure_is_quasi_steady =
                fabsf(pressure_rate_bar_s) < g_gate_dpdt;
            const bool pressure_supports_conductance =
                pressure_bar > g_gate_p;

            if (pressure_is_quasi_steady &&
                flow_is_measureable &&
                pressure_supports_conductance) {
                const float instantaneous_conductance =
                    clampf(
                        flow_ml_s / pressure_bar,
                        gmin,
                        gmax);

                m_G +=
                    ema_alpha * (instantaneous_conductance - m_G);
            }

            // 3. During a genuine pressure rise, flow not attributable to the
            //    puck is hydraulic charging flow: C = net-flow / dP/dt.
            const bool pressure_is_charging =
                pressure_rate_bar_s > c_gate;

            if (pressure_is_charging && flow_is_measureable) {
                const float charging_flow_ml_s =
                    flow_ml_s - m_G * pressure_bar;
                const bool compliance_is_observable =
                    charging_flow_ml_s > qnet_gate;

                if (compliance_is_observable) {
                    const float instantaneous_compliance =
                        clampf(
                            charging_flow_ml_s / pressure_rate_bar_s,
                            cmin,
                            cmax);

                    m_C +=
                        ema_alpha * (instantaneous_compliance - m_C);
                }
            }
        }

        // 4. Classify channeling without changing actuation. The expected puck
        //    flow is G_hat * pressure plus a small tolerance for measurement noise.
        const float expected_flow_ml_s =
            CHANNEL_FLOW_FACTOR * m_G * pressure_bar +
            CHANNEL_FLOW_OFFSET_ML_S;
        const bool pressure_supports_channel_detection =
            pressure_bar > CHANNEL_OBSERVER_MIN_PRESSURE_BAR;

        m_channeling =
            flow_ml_s > expected_flow_ml_s &&
            pressure_supports_channel_detection;
        m_last_qmeas = flow_ml_s;
    }

    float pmedian(float pressure_bar) {
        if (p_med_n <= 1) {
            return pressure_bar;
        }

        const int window_size =
            p_med_n > PRESSURE_MEDIAN_MAX_SAMPLES
                ? PRESSURE_MEDIAN_MAX_SAMPLES
                : p_med_n;
        if (m_pcount < window_size) {
            m_pbuf[m_pcount++] = pressure_bar;
        } else {
            for (int i = 1; i < window_size; ++i) {
                m_pbuf[i - 1] = m_pbuf[i];
            }
            m_pbuf[window_size - 1] = pressure_bar;
        }

        float sorted[PRESSURE_MEDIAN_MAX_SAMPLES] = {};
        for (int i = 0; i < m_pcount; ++i) {
            sorted[i] = m_pbuf[i];
        }

        for (int i = 1; i < m_pcount; ++i) {
            const float value = sorted[i];
            int insertion = i - 1;

            while (insertion >= 0 && sorted[insertion] > value) {
                sorted[insertion + 1] = sorted[insertion];
                insertion--;
            }
            sorted[insertion + 1] = value;
        }

        return sorted[m_pcount / 2];
    }

    // ---------- reference governor: feasible P_ref + dP_ref/dt (NO measured-P tether) ----------
    float advanceRef(float command_bar, float dt_s) {
        const float requested_rate_bar_s =
            (command_bar - m_r) / ref_tc;
        const float rate_bar_s =
            clampf(
                requested_rate_bar_s,
                -ref_fall,
                ref_rise);

        m_r += rate_bar_s * dt_s;

        const bool overshot_upward =
            rate_bar_s > 0.0f && m_r > command_bar;
        const bool overshot_downward =
            rate_bar_s < 0.0f && m_r < command_bar;

        if (overshot_upward || overshot_downward) {
            m_r = command_bar;
        }

        return rate_bar_s;
    }

    // ---------- inner flow: SLOW authority-adapted feed-forward ----------
    float innerFlow(
        float flow_setpoint_ml_s,
        float measured_flow_ml_s,
        float pressure_bar,
        float dt_s) {
        const float nominal_flow_ml_s =
            pumpFlow(m_last_duty, pressure_bar);
        const bool authority_is_observable =
            m_last_duty >= k_duty_gate &&
            nominal_flow_ml_s > AUTHORITY_MIN_NOMINAL_FLOW_ML_S &&
            measured_flow_ml_s > AUTHORITY_MIN_MEASURED_FLOW_ML_S &&
            pressure_bar > AUTHORITY_MIN_PRESSURE_BAR;

        if (!isFlowMeasurementFault(measured_flow_ml_s, pressure_bar) &&
            authority_is_observable) {
            const float instantaneous_authority =
                clampf(
                    measured_flow_ml_s / nominal_flow_ml_s,
                    k_min,
                    k_max);
            const float authority_alpha =
                1.0f - expf(-dt_s / k_tc);

            m_k_hat +=
                authority_alpha * (instantaneous_authority - m_k_hat);
            m_k_hat = clampf(m_k_hat, k_min, k_max);
        }

        const float requested_flow_ml_s =
            fmaxf(flow_setpoint_ml_s, 0.0f);
        const float authority =
            fmaxf(m_k_hat, AUTHORITY_DIVISOR_FLOOR);
        const float requested_duty =
            (requested_flow_ml_s / authority - QMAX_B) /
            QMAX_A;
        const float duty =
            clampf(requested_duty, 0.0f, 1.0f);

        m_last_duty = duty;
        return duty;
    }

    bool isFlowMeasurementFault(float flow_ml_s, float pressure_bar) const {
        // Near-zero flow during substantial duty suggests a dropped sensor sample.
        // Excess flow above 1.4x the full-duty pump model is physically implausible.
        return (flow_ml_s < FLOW_FAULT_LOW_ML_S &&
                m_last_duty > FLOW_FAULT_ACTIVE_DUTY) ||
            (flow_ml_s >
                FLOW_FAULT_FULL_DUTY_RATIO *
                    pumpFlow(1.0f, pressure_bar) +
                FLOW_FAULT_OFFSET_ML_S);
    }

    static float qcap(float pressure) {
        const float nonnegative_pressure_bar =
            fmaxf(pressure, 0.0f);
        const float maximum_flow_ml_s =
            QCAP_ZERO_BAR_FLOW -
            QCAP_PRESSURE_SLOPE *
                (nonnegative_pressure_bar -
                 QCAP_REFERENCE_PRESSURE);

        return fmaxf(maximum_flow_ml_s, 0.0f);
    }

    static float clampf(float value, float lower, float upper) {
        if (value < lower) {
            return lower;
        }
        if (value > upper) {
            return upper;
        }
        return value;
    }
};
