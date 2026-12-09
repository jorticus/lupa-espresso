"""cascade_controller_ref.py -- ROBUST 2-DOF flow-primary espresso pressure/flow controller (S43e/f).

Reference twin (firmware-mirrorable pure math). Designed from the industry review (DE1 frame/limit +
pulse philosophy) + our instrumentation advantage (measured flow1 pump throughput, flow2 OPV return)
+ 2-DOF/cascade control theory. Replaces the fragile adaptive single-loop pressure PID.

STRUCTURE
  estimator (C_hat,G_hat)  -- kept ONLY as (a) 2-DOF FEED-FORWARD and (b) a regime/channeling OBSERVER;
                              NEVER schedules feedback gains (that was the stale-C 7x over-gain bug).
  reference governor       -- shapes a physically-feasible P_ref(t) + dP_ref/dt toward the command.
  OUTER pressure (2-DOF)   -- Q_sp = [G_hat*P_ref + C_hat*dP_ref/dt] (FF, performance; errors self-
                              correct) + fixed conservative-gain PI on (P_ref - median P) (stability,
                              immune to the estimates). Bounded [0,Qmax], slew-limited, no derivative.
  pressure LIMIT           -- continuous/hysteretic: reduce Q_sp when median P exceeds the ceiling
                              (flow-led frames) -- NO hard duty cut (that is a relay/bang-bang anti-
                              pattern). A separate LATCHED abort is the catastrophic safety.
  INNER flow (actuator)    -- duty = inv_pump_map(Q_sp,P) FF + gentle integral trim on MEASURED flow1;
                              the trim can drive duty->1 so the FF's qcap self-cap never limits it ->
                              pump-authority (hot/cold/wear) error is REJECTED, not estimated.

The manipulated variable is always MEAN FLOW; pressure is regulated SLOWLY (below the ~0.7 bar ripple).
"""
import math

QMAX_A = 5.02
QMAX_B = 1.64
QCAP_ZERO_BAR_FLOW = 7.26
QCAP_PRESSURE_SLOPE = 0.31
QCAP_REFERENCE_PRESSURE = 1.9
DEFAULT_INITIAL_PRESSURE = 0.1

MIN_CONTROL_DT_S = 1e-4
MAX_CONTROL_DT_S = 0.5
PREINFUSION_COMMAND_FLOOR_BAR = 1.0
HANDOFF_CONDUCTANCE_PRESSURE_BAR = 1.0
HANDOFF_CONDUCTANCE_FLOW_ML_S = 0.5
AUTHORITY_MIN_NOMINAL_FLOW_ML_S = 1.5
AUTHORITY_MIN_MEASURED_FLOW_ML_S = 0.3
AUTHORITY_MIN_PRESSURE_BAR = 1.0
AUTHORITY_DIVISOR_FLOOR = 0.2
FLOW_FAULT_LOW_ML_S = 0.2
FLOW_FAULT_ACTIVE_DUTY = 0.4
FLOW_FAULT_FULL_DUTY_RATIO = 1.4
FLOW_FAULT_OFFSET_ML_S = 1.0
CHANNEL_BASELINE_TC_S = 8.0
CHANNEL_MIN_PRESSURE_BAR = 3.0
CHANNEL_MIN_BASE_CONDUCTANCE = 0.02
CHANNEL_PERSIST_INCREMENT = 2
CHANNEL_PERSIST_HEADROOM = 6
CHANNEL_FLOW_FACTOR = 1.8
CHANNEL_FLOW_OFFSET_ML_S = 1.0
CHANNEL_OBSERVER_MIN_PRESSURE_BAR = 2.0
PRESSURE_MEDIAN_MAX_SAMPLES = 8
CONDITION_NO_PUCK_DUTY = 0.6
CONDITION_NO_PUCK_FLOW_ML_S = 4.0
CONDITION_NO_PUCK_PRESSURE_BAR = 2.5
CONDITION_BLOCKED_PRESSURE_BAR = 9.9
CONDITION_BLOCKED_FLOW_ML_S = 1.5


def pump_flow(duty, pressure):
    if duty <= 0.0:
        return 0.0
    qcap = max(
        0.0,
        QCAP_ZERO_BAR_FLOW
        - QCAP_PRESSURE_SLOPE
        * (max(pressure, 0.0) - QCAP_REFERENCE_PRESSURE),
    )
    return max(0.0, min(QMAX_A * duty + QMAX_B, qcap))


class CascadeController:
    def __init__(self,
                 # --- outer pressure 2-DOF (fixed, conservative; TUNED S52h against the realistic
                 #     ensemble + a 3x-dead-time robustness barrier). KEY tuning finding: in an
                 #     estimator-OUT cascade the FEED-FORWARD is the divergence hazard (open-loop
                 #     G_hat*r injection when G_hat is noisy/inflated -> overshoot -> OPV breach),
                 #     NOT the feedback gain. So ff_gain is LOW (0.12) and the self-correcting PI
                 #     carries steady state: this set is the ONLY one that never diverged through
                 #     3x dead time + 1.6x noise + 0.8x authority (validate_cascade.py). ---
                 kp_o=0.75, ki_o=0.40, q_max=6.5, p_deadband=0.06, q_slew=6.0,
                 ref_rise=4.0, ref_fall=1.2, ref_tc=0.80,
                 approach_gap=1.5, approach_iclamp=1.2, approach_max_s=4.0,
                 # --- flow-limited preinfusion (S52i): until pressure is established (water-full),
                 #     cap the flow setpoint to preinfuse_q so a compliance collapse (air->water)
                 #     cannot slam P past the command to the OPV. Releases ONE-WAY when measured P
                 #     first reaches preinfuse_exit_frac*command -> opens full authority, never
                 #     re-engages within a shot (cannot latch a hold -> S52e-safe by construction). ---
                 preinfuse_q=3.0, preinfuse_exit_frac=0.8,
                 # release the preinfusion cap after preinfuse_max_s regardless of pressure -- a weak/
                 # coarse puck may NEVER reach exit_frac*cmd at the capped flow, so without this the
                 # cap sticks on and starves the loop of authority (observed on shot #5: flow pinned
                 # ~3 mL/s, P stuck ~5 bar). Time release opens full authority so the loop can at
                 # least try to reach the command.
                 preinfuse_max_s=12.0,
                 # --- pressure limiting (continuous, hysteretic) ---
                 lim_margin=0.6, lim_gain=2.5,
                 # --- inner flow: SLOW pump-authority-adapted feed-forward (NO fast flow PI: the
                 #     ~1.7 edge/tick flow signal is too noisy to close a fast loop on). k_hat is a
                 #     bounded, slow (k_tc s) estimate of delivered/nominal flow -> rejects hot/cold/
                 #     wear authority error AND removes the inv_pump_map qcap self-cap. ---
                 k_hat0=0.7, k_min=0.35, k_max=1.05, k_tc=3.0, k_duty_gate=0.3,
                 # --- estimator (FF + observer only) ---
                 c0=0.3, g0=0.1, ema_tc=2.5, c_gate=0.3, cmin=0.15, cmax=10.0,
                 gmin=0.02, gmax=1.0, g_gate_dpdt=0.15, g_gate_p=0.5, q_gate=0.5, qnet_gate=0.1,
                 # --- pressure median window (0.3-0.5 s multi-stroke, ripple-robust) ---
                 p_med_n=4,
                 # --- channeling backoff (optional, default OFF): sustained-channel debounce + a
                 #     bounded flow-limit reduction. chan_backoff_frac=0 disables it. ---
                 chan_backoff_frac=0.0, chan_persist_gate=8, chan_ratio=1.6,
                 # --- FF authority (0..1): trust the (noisy online) G/C feed-forward only PARTLY
                 #     (0.12) -- see the tuning note above; high FF was the OPV-breach source. ---
                 ff_gain=0.12):
        self.kp_o = kp_o; self.ki_o = ki_o; self.q_max = q_max
        self.p_deadband = p_deadband; self.q_slew = q_slew
        self.ref_rise = ref_rise; self.ref_fall = ref_fall; self.ref_tc = ref_tc
        self.approach_gap = approach_gap; self.approach_iclamp = approach_iclamp
        self.approach_max_s = approach_max_s
        self.preinfuse_q = preinfuse_q; self.preinfuse_exit_frac = preinfuse_exit_frac
        self.preinfuse_max_s = preinfuse_max_s
        self.lim_margin = lim_margin; self.lim_gain = lim_gain
        self.k_hat0 = k_hat0; self.k_min = k_min; self.k_max = k_max
        self.k_tc = k_tc; self.k_duty_gate = k_duty_gate
        self.c0 = c0; self.g0 = g0; self.ema_tc = ema_tc; self.c_gate = c_gate
        self.cmin = cmin; self.cmax = cmax; self.gmin = gmin; self.gmax = gmax
        self.g_gate_dpdt = g_gate_dpdt; self.g_gate_p = g_gate_p; self.q_gate = q_gate; self.qnet_gate = qnet_gate
        self.p_med_n = max(1, int(p_med_n)); self.ff_gain = ff_gain
        self.chan_backoff_frac = chan_backoff_frac; self.chan_persist_gate = chan_persist_gate
        self.chan_ratio = chan_ratio
        self.q_ceiling_backoff_min = 1.8   # never back off below the min stable continuous flow
        self.reset()

    def reset(self, p0=DEFAULT_INITIAL_PRESSURE):
        self.C = self.c0; self.G = self.g0; self.prevP = None
        self.r = p0                 # reference pressure
        self.integ_o = 0.0          # outer PI integrator (flow-domain, mL/s)
        self.q_sp = 0.0             # standing flow setpoint (mL/s)
        self.k_hat = self.k_hat0    # slow pump-authority estimate
        self.last_duty = 0.0
        self.p_hist = []
        self.channeling = False     # observer flag
        self.last_qmeas = 0.0       # last measured flow (for the condition-monitor observer)
        self.chan_persist = 0       # sustained-channel debounce counter
        self.chan_backoff_active = False
        self.G_base = self.g0       # slow baseline of G_hat (for sustained-channel detection)
        self.preinf_active = True   # flow-limited preinfusion until pressure is established (one-way)
        self.preinf_t = 0.0         # elapsed closed-loop time for the preinfusion timeout
        self.approach_t = 0.0       # elapsed time of the current large ref->pm gap (approach anti-windup)

    # ---------- estimator: FF + observation ONLY (never gain scheduling) ----------
    def _update_estimator(self, pm, q_in_prev, dt):
        a = 1.0 - math.exp(-dt / self.ema_tc)
        if self.prevP is None:
            self.prevP = pm; dpdt = 0.0
        else:
            dpdt = (pm - self.prevP) / dt
        self.prevP = pm
        # FLOW-GLITCH REJECTION (mirrors the k_hat inner-flow fault gate): a sensor dropout (flow ~0
        # while the pump is driving) or an implausible spike (flow above the physical pump maximum) must
        # NOT poison G_hat/C_hat. The estimator is already FF-only (light), pressure-gated, clamped and
        # EMA-smoothed, so glitch impact is small; this makes the rejection explicit and consistent.
        flow_fault = (
            q_in_prev < FLOW_FAULT_LOW_ML_S
            and self.last_duty > FLOW_FAULT_ACTIVE_DUTY
        ) or (
            q_in_prev
            > FLOW_FAULT_FULL_DUTY_RATIO * pump_flow(1.0, pm)
            + FLOW_FAULT_OFFSET_ML_S
        )
        if not flow_fault:
            if abs(dpdt) < self.g_gate_dpdt and q_in_prev > self.q_gate and pm > self.g_gate_p:
                g_inst = max(self.gmin, min(self.gmax, q_in_prev / pm))
                self.G += a * (g_inst - self.G)
            if dpdt > self.c_gate and q_in_prev > self.q_gate:
                q_net = q_in_prev - self.G * pm
                if q_net > self.qnet_gate:
                    c_inst = max(self.cmin, min(self.cmax, q_net / dpdt))
                    self.C += a * (c_inst - self.C)
        # channeling observer: measured flow >> expected G*P (does NOT touch gains)
        self.channeling = (
            q_in_prev
            > CHANNEL_FLOW_FACTOR * self.G * pm + CHANNEL_FLOW_OFFSET_ML_S
        ) and pm > CHANNEL_OBSERVER_MIN_PRESSURE_BAR
        self.last_qmeas = q_in_prev
        return dpdt

    def _pmed(self, p_meas):
        if self.p_med_n <= 1:
            return p_meas
        window_size = min(self.p_med_n, PRESSURE_MEDIAN_MAX_SAMPLES)
        self.p_hist.append(p_meas)
        if len(self.p_hist) > window_size:
            self.p_hist.pop(0)
        s = sorted(self.p_hist)
        return s[len(s) // 2]

    # ---------- reference governor: feasible P_ref + dP_ref/dt ----------
    def _advance_ref(self, p_cmd, dt):
        # first-order approach shaped by a physical rise/fall rate cap -> smooth dP_ref/dt for the FF.
        rate = (p_cmd - self.r) / self.ref_tc
        rate = max(-self.ref_fall, min(self.ref_rise, rate))
        self.r += rate * dt
        # never lead past the command
        if (rate > 0 and self.r > p_cmd) or (rate < 0 and self.r < p_cmd):
            self.r = p_cmd
        return rate

    # ---------- inner flow: SLOW authority-adapted feed-forward (no fast loop on noisy flow) ----------
    def _inner_flow(self, q_sp, q_meas, pm, dt):
        # slow pump-authority estimate k_hat = delivered/nominal, gated to mid/high duty + valid flow,
        # bounded, biased toward nominal. This is a SLOW calibration, not a per-tick feedback loop, so
        # the ~48% flow noise averages out instead of driving duty.
        q_nom = pump_flow(self.last_duty, pm)
        fault = (
            q_meas < FLOW_FAULT_LOW_ML_S
            and self.last_duty > FLOW_FAULT_ACTIVE_DUTY
        ) or (
            q_meas
            > FLOW_FAULT_FULL_DUTY_RATIO * pump_flow(1.0, pm)
            + FLOW_FAULT_OFFSET_ML_S
        )
        if (
            not fault
            and self.last_duty >= self.k_duty_gate
            and q_nom > AUTHORITY_MIN_NOMINAL_FLOW_ML_S
            and q_meas > AUTHORITY_MIN_MEASURED_FLOW_ML_S
            and pm > AUTHORITY_MIN_PRESSURE_BAR
        ):
            k_inst = max(self.k_min, min(self.k_max, q_meas / q_nom))
            ak = 1.0 - math.exp(-dt / self.k_tc)
            self.k_hat += ak * (k_inst - self.k_hat)
            self.k_hat = max(self.k_min, min(self.k_max, self.k_hat))
        # authority-corrected inverse of q = k_hat*(A*u+B) (capped by qcap in the plant). Solve for u;
        # if the ask exceeds what the pump can deliver, u saturates at 1.0 (NO qcap self-cap here).
        u = (
            max(q_sp, 0.0) / max(self.k_hat, AUTHORITY_DIVISOR_FLOOR)
            - QMAX_B
        ) / QMAX_A
        duty = max(0.0, min(1.0, u))
        self.last_duty = duty
        return duty

    def handoff(self, p_meas, duty_now, q_in_now):
        """Bumpless transfer from open-loop FILL into closed loop."""
        self.r = p_meas
        self.prevP = p_meas
        if (
            p_meas > HANDOFF_CONDUCTANCE_PRESSURE_BAR
            and q_in_now > HANDOFF_CONDUCTANCE_FLOW_ML_S
        ):
            self.G = max(self.gmin, min(self.gmax, q_in_now / p_meas))
        self.q_sp = max(0.0, min(self.q_max, q_in_now))
        self.integ_o = 0.0
        self.last_duty = duty_now
        # seed k_hat from the current (flowing) operating point so the first duty is ~bumpless
        q_nom = pump_flow(duty_now, p_meas)
        if (
            q_nom > AUTHORITY_MIN_NOMINAL_FLOW_ML_S
            and q_in_now > AUTHORITY_MIN_MEASURED_FLOW_ML_S
            and duty_now >= self.k_duty_gate
        ):
            self.k_hat = max(self.k_min, min(self.k_max, q_in_now / q_nom))
        self.p_hist = [p_meas]

    def armPreinfusion(self):
        """Re-engage the one-way flow-limited preinfusion rise. Called by the PROFILE SEQUENCER (which
        knows the stage semantics) on a large upward SetPressure STEP -- e.g. Bloom's post-soak
        re-pressurization into a now-stiff water-full puck -- so the pump ramps pressure up gently
        instead of slamming past the OPV. This is a pure sequencing hook: it only re-arms the EXISTING
        (validated) preinfusion cap; it adds NO estimator coupling and does not touch the controller
        math. Releases one-way exactly like the shot-start preinfusion (on P>=exit_frac*cmd or timeout).
        """
        self.preinf_active = True
        self.preinf_t = 0.0

    def disarmPreinfusion(self):
        """Cancel the flow-limited preinfusion cap. Called after an OPEN-LOOP 100%-duty FILL/CHARGE that
        already pressurized the system (BrewControl): the charge did the gentle-fill job, so the cascade
        should regulate at full authority (the low-flow cap would only starve a permeable puck that the
        FILL could not push past exit_frac*cmd). Pure sequencing hook; no controller-math change."""
        self.preinf_active = False

    # ---------- PRESSURE-target tick (outer 2-DOF -> inner flow) ----------
    def tick(self, p_cmd, p_meas, q_meas, dt):
        dt = max(MIN_CONTROL_DT_S, min(MAX_CONTROL_DT_S, dt))
        pm = self._pmed(p_meas)
        self._update_estimator(pm, q_meas, dt)
        rate = self._advance_ref(p_cmd, dt)
        # flow-limited preinfusion: release the cap ONE-WAY once pressure is established (water-full)
        # OR after the preinfusion timeout (a weak puck that can't reach exit_frac*cmd at the cap).
        if self.preinf_active:
            self.preinf_t += dt
            if (p_cmd > PREINFUSION_COMMAND_FLOOR_BAR
                    and pm >= self.preinfuse_exit_frac * p_cmd) \
                    or self.preinf_t >= self.preinfuse_max_s:
                self.preinf_active = False
        q_lim = self.preinfuse_q if self.preinf_active else self.q_max
        # CHANNELING BACKOFF (optional, default OFF): trigger on a SUSTAINED conductance rise (G_hat
        # climbing well above its slow baseline = the puck loosening/channeling), not the transient
        # flow-spike observer flag (which G_hat adapts away). When sustained, gently CAP the flow to let
        # the puck reseal. Safe by construction -- it only REDUCES the flow limit (never the reference,
        # so no S52e latch), is bounded (chan_backoff_frac), and releases when G_hat falls back. Default
        # chan_backoff_frac=0 (inert): it is a control action + a taste choice -> enable it supervised.
        self.G_base += (
            1.0 - math.exp(-dt / CHANNEL_BASELINE_TC_S)
        ) * (self.G - self.G_base)
        sustained_chan = (
            pm > CHANNEL_MIN_PRESSURE_BAR
            and self.G > self.chan_ratio * self.G_base
            and self.G_base > CHANNEL_MIN_BASE_CONDUCTANCE
        )
        if sustained_chan:
            self.chan_persist = min(
                self.chan_persist + CHANNEL_PERSIST_INCREMENT,
                self.chan_persist_gate + CHANNEL_PERSIST_HEADROOM,
            )
        else:
            self.chan_persist = max(self.chan_persist - 1, 0)
        self.chan_backoff_active = (self.chan_backoff_frac > 0.0 and
                                    self.chan_persist >= self.chan_persist_gate)
        if self.chan_backoff_active:
            # cap flow at a fraction of the BASELINE (pre-channel) sustaining flow G_base*r, so it
            # actually reduces extraction through the channel (a fraction of q_max rarely binds).
            q_lim = min(q_lim, max(self.q_ceiling_backoff_min,
                                   (1.0 - self.chan_backoff_frac) * self.G_base * self.r))
        q_ff = self.ff_gain * (self.G * self.r + self.C * max(rate, 0.0))
        e = self.r - pm
        ed = 0.0 if abs(e) < self.p_deadband else (e - math.copysign(self.p_deadband, e))
        q_unclamped = q_ff + self.kp_o * ed + self.integ_o
        q_target = max(0.0, min(q_lim, q_unclamped))
        # slew-limit the flow setpoint (mL/s per s)
        dq = q_target - self.q_sp
        dq = max(-self.q_slew * dt, min(self.q_slew * dt, dq))
        self.q_sp += dq
        # outer integral with back-calc anti-windup against the [0,q_lim] clamp + slew (the preinfuse
        # cap participates here, so the integrator does NOT wind up while flow is limited)
        self.integ_o += (self.ki_o * ed + 1.0 * (self.q_sp - q_unclamped)) * dt
        self.integ_o = max(-self.q_max, min(self.q_max, self.integ_o))
        # APPROACH anti-windup (S52z settle-in overshoot): while measured pressure is far below the
        # reference (a large upward step into a still-FILLING system -- the 4->brew handoff, where the
        # air regime 4-8 bar cannot pressurize yet), the pressure error is genuine but UN-actionable, so
        # integrating it just winds up and overshoots when the plant finally stiffens. Clamp the
        # integrator to a small bound during that gap -- but ONLY for the first approach_max_s of a
        # CONTINUOUS gap, then release, so a legitimately slow/permeable puck (which stays below the ref
        # for a long time and NEEDS integral to reach target) is not latched under-driving. The P + FF
        # terms drive full authority throughout; the timer resets whenever pm catches up.
        if (self.r - pm) > self.approach_gap:
            self.approach_t += dt
            if self.approach_t <= self.approach_max_s:
                self.integ_o = max(-self.approach_iclamp, min(self.approach_iclamp, self.integ_o))
        else:
            self.approach_t = 0.0
        return self._inner_flow(self.q_sp, q_meas, pm, dt)

    # ---------- FLOW-target tick (flow-led frame + continuous pressure ceiling) ----------
    def tickFlow(self, q_cmd, p_meas, q_meas, p_ceiling, dt):
        dt = max(MIN_CONTROL_DT_S, min(MAX_CONTROL_DT_S, dt))
        pm = self._pmed(p_meas)
        self._update_estimator(pm, q_meas, dt)
        self.approach_t = 0.0
        self.r = pm  # keep the pressure reference tracking for a bumpless switch back
        q_cmd = max(0.0, min(q_cmd, self.q_max))
        # continuous, hysteretic pressure ceiling: smoothly cut the flow setpoint as P nears ceiling
        over = pm - (p_ceiling - self.lim_margin)
        q_sp = q_cmd
        if over > 0:
            q_sp = max(0.0, q_cmd - self.lim_gain * over)
        # slew
        dq = q_sp - self.q_sp
        dq = max(-self.q_slew * dt, min(self.q_slew * dt, dq))
        self.q_sp += dq
        # BUMPLESS back-transfer: keep the outer-pressure PI integrator consistent with the standing
        # flow setpoint (r is tracking pm here), so a switch back to pressure mode starts at exactly
        # this q_sp (no duty jump). q_target|P = ff_gain*G*r + kp*~0 + integ_o == q_sp  =>  set integ:
        self.integ_o = self.q_sp - self.ff_gain * self.G * self.r
        self.integ_o = max(-self.q_max, min(self.q_max, self.integ_o))
        return self._inner_flow(self.q_sp, q_meas, pm, dt)

    # ---------- diagnostics parity ----------
    def complianceEstimate(self): return self.C
    def conductanceEstimate(self): return self.G
    def feasibleReference(self): return self.r
    def flowSetpoint(self): return self.q_sp
    def channelingFlag(self): return self.channeling

    # ---------- abnormal-condition monitor (pure OBSERVER: classifies the shot state, NO control
    #            action -- BrewControl/telemetry may debounce + display it). Codes:
    #            0 NORMAL, 1 NO_PUCK (pumping hard, flowing, no pressure builds),
    #            2 BLOCKED/TOO_TIGHT (pegged near the OPV at very low flow),
    #            3 CHANNELING/LOOSE (flow >> expected G*P). ----------
    COND_NORMAL, COND_NO_PUCK, COND_BLOCKED, COND_CHANNELING = 0, 1, 2, 3

    def conditionCode(self):
        pm = self.prevP if self.prevP is not None else 0.0
        q = self.last_qmeas
        if (
            self.last_duty > CONDITION_NO_PUCK_DUTY
            and q > CONDITION_NO_PUCK_FLOW_ML_S
            and pm < CONDITION_NO_PUCK_PRESSURE_BAR
        ):
            return self.COND_NO_PUCK          # driving hard, water flowing, pressure never builds
        if (
            pm > CONDITION_BLOCKED_PRESSURE_BAR
            and q < CONDITION_BLOCKED_FLOW_ML_S
        ):
            return self.COND_BLOCKED           # near OPV at negligible flow -> over-restricted / blind
        if self.channeling:
            return self.COND_CHANNELING        # measured flow >> G*P
        return self.COND_NORMAL


# --------------------------- quick self-test ---------------------------
if __name__ == "__main__":
    import random, statistics as st
    from tools.sim_toolkit.plant.puck_plant import PuckPlant
    from tools.sim_toolkit.plant.profile_sim import make_puck
    DT = 0.1
    def cmd(t): return 3.0 if t < 4.0 else 8.0
    def run(auth, G0, seed=1):
        rng = random.Random(seed)
        pp = {"authority": auth, "A": 5.02, "B": 1.64, "qcap0": 7.26, "qcap_slope": 0.31,
              "N": 7, "half_cycle_s": 0.01}
        plant = PuckPlant(make_puck(rng, G0), rng, dead_time_s=0.065, channeling=False,
                          plant_overrides={"air_fill_ml": 8.0, "C_floor": 0.19, "C_air": 0.3, "pump_params": pp})
        plant.P = 0.72
        c = CascadeController(); c.reset(plant.P)
        P = plant.P; qprev = 0.0; fh = []; handed = False; t0 = None; log = []
        for k in range(360):
            t = k * DT
            pm = max(0.0, P + rng.gauss(0, 0.03))
            qr = max(0.0, qprev + rng.gauss(0, 1.3)); fh.append(qr); fh = fh[-5:]; qm = sum(fh) / len(fh)
            if not handed:
                duty = 1.0
                if pm >= 0.5 or t >= 6: c.handoff(pm, duty, qm); handed = True; t0 = t
            else:
                duty = c.tick(cmd(t - t0), pm, qm, DT)
            P = plant.step_control_tick(duty, DT); qprev = plant.last_tick_pump_flow
            if handed: log.append((t - t0, P, duty))
        hold = [r for r in log if r[0] >= 8.0]
        Pv = [r[1] for r in hold]; Dv = [r[2] for r in hold]
        rms = math.sqrt(sum((p - 8.0) ** 2 for p in Pv) / len(Pv))
        dD = st.mean(abs(Dv[i] - Dv[i - 1]) for i in range(1, len(Dv)))
        print(f"auth={auth} G0={G0}: Pmean={st.mean(Pv):.2f} RMS={rms:.2f} dDuty={dD:.3f} duty={st.mean(Dv):.2f}")
    print("2-DOF cascade self-test (step to 8 bar):")
    for a, g in [(0.56, 0.34), (0.45, 0.20), (0.80, 0.10), (0.70, 0.55)]:
        run(a, g)
