"""puck_plant.py - physically-grounded, time-varying, nonlinear espresso-puck plant
model for offline controller validation (NO hardware).

Extends the earlier linear-restrictor sim (Q_out = G*P, static) to a real coffee puck.
Grounded in porous-media physics; specific numeric ranges are tuned from the puck-research
subagent + practitioner data (flagged where literature is thin).

=== Physics ===
Darcy's law (laminar flow through a porous bed):
    Q = (k*A)/(mu*L) * dP           [linear in dP => n=1 baseline]
  k   = permeability (Kozeny-Carman): k = eps^3 * d^2 / (180*(1-eps)^2)
  eps = porosity, d = particle diameter, A = basket area, L = bed depth, mu = viscosity
=> conductance G0 = k*A/(mu*L) in mL/s/bar after unit conversion.

Grind/dose/tamp scaling (all via k, A, L):
  - finer grind: d smaller -> k ~ d^2 -> G ~ d^2  (halving grind ~ 4x resistance)
  - more dose:  L larger  -> G ~ 1/L
  - harder tamp: eps smaller -> k ~ eps^3/(1-eps)^2 -> G drops steeply

Hot viscosity: mu(93C)~0.30 mPa.s vs mu(20C)~1.0 -> Gwet ~ 3x higher hot than cold
  (couples to char-temp; validation runs a hot-factor).

Time-varying resistance within a shot R(t)=1/G(t):
  (a) preinfusion wetting+swelling: dry bed low-resistance, then grounds hydrate and
      swell -> resistance RISES to nominal over tau_wet.
  (b) fines migration / compaction: resistance RISES gradually through the shot.
  (c) late erosion / solubles washout: resistance can FALL late.
Net: flow at constant pressure typically DECLINES over a shot (resistance rises); the
model superimposes (a)+(b)+(c) with signed rates.

Compaction nonlinearity: higher dP compresses the bed -> eps down -> G down. Modeled as
  G_eff = G(t) / (1 + beta*P)   [beta>0: resistance rises with pressure -> sub-linear Q(P)]

Channeling: a crack/void opens a low-resistance bypass -> G jumps UP (flow spike at fixed
pressure), partially reseals. Modeled as a stochastic multiplicative step with decay.

Compliance C(P): validated two-regime air->water-full envelope (0.9 + 5.1*exp(-P/2.5)),
with a per-puck trapped-air scale.
"""
import math, random

# ----- default puck parameter ranges (tuned from research; PLACEHOLDER-flagged where thin) -----
PUCK_DEFAULTS = {
    # nominal water-full conductance G0 (mL/s/bar) for a "normal" espresso puck at brew temp.
    # Research-calibrated (agent 1145b609): normal ~2 mL/s at 9 bar => G0 ~ 0.20 [prac,lit].
    "G0_nominal": 0.20,
    "G0_range": (0.05, 0.65),        # ristretto 0.04-0.10 .. fast 0.35-0.65 mL/s/bar [prac]
    "n_exponent": 1.0,               # Darcy-linear confirmed (Re<<1, creeping flow) [lit]
    "beta_compaction": 0.03,         # G_eff = G/(1+beta*P); resistance rise with P [ASSUMED]
    "beta_range": (0.0, 0.08),
    # time-varying resistance (fractions of nominal G, per second) [research-calibrated]
    "tau_wet_s": 8.0,                # preinfusion wetting/swell tau 5-15 s [prac]
    "wet_start_frac": 2.0,           # dry/early G is ~1.5-3x looser (R rises 1.5-3x when wet) [prac]
    "compaction_rate_per_s": 0.010,  # mid-shot flow falls ~20-40% over 25 s [prac]
    "erosion_rate_per_s": 0.004,     # fractional G rise/s late (resistance fall) [prac,low]
    "erosion_start_s": 18.0,
    # channeling
    "channel_prob_per_s": 0.02,      # hazard rate of a channel event [ASSUMED]
    "channel_gain_range": (1.5, 4.0),# flow spike x1.5-4 typical (x5-10 gross edge) [prac]
    "channel_decay_s": 2.0,          # reseal / erosion-channel onset tau 0.5-3 s [prac]
    # compliance (trapped air)
    "C_air_scale_range": (0.5, 1.6), # per-puck multiplier on the air term
    # temperature/viscosity
    "hot_visc_factor": 1.0,          # 1.0 = at brew temp; validation also runs cold (~0.33)
}

P_OPV = 11.0

def sample_puck(rng, base=None):
    """Draw one puck's parameters from the realistic distributions (puck-to-puck variability)."""
    p = dict(base or PUCK_DEFAULTS)
    lo, hi = p["G0_range"]
    # log-uniform over the resistance range (grind is roughly log in resistance)
    p["G0"] = math.exp(rng.uniform(math.log(lo), math.log(hi)))
    p["beta"] = rng.uniform(*p["beta_range"])
    p["C_air_scale"] = rng.uniform(*p["C_air_scale_range"])
    p["n"] = p["n_exponent"]
    # jitter the within-shot rates +/-50%
    p["compaction_rate"] = p["compaction_rate_per_s"] * rng.uniform(0.5, 1.5)
    p["erosion_rate"] = p["erosion_rate_per_s"] * rng.uniform(0.5, 1.5)
    p["tau_wet"] = p["tau_wet_s"] * rng.uniform(0.6, 1.4)
    p["wet_start"] = p["wet_start_frac"] * rng.uniform(0.9, 1.2)
    return p


class PumpModel:
    """Zero-cross-quantized vibratory (solenoid) pump -- models the PWM/SSR actuator the
    continuous pump map hides.

    Firmware drives the pump with an LEDC PWM (default 15 Hz, see IO.cpp ledcAttachChannel)
    through a solid-state relay with ZERO-CROSSING detection. The SSR can only switch at AC
    zero crossings, so the ON time per PWM period is an INTEGER number of mains half-cycles
    (10 ms at 50 Hz). The vibratory pump delivers one ~fixed-volume STROKE per fired half-cycle
    at the droop-limited full-duty flow q_full(P). Consequences a continuous map q=5.02u+1.64
    cannot represent:
      - a MINIMUM non-zero flow (one half-cycle per period) and a FLOW QUANTUM q_full/N,
      - so a steady demand that falls BETWEEN quantum levels forces the loop to alternate
        adjacent levels (pulsing) -- the observed low-flow duty chatter.

    Parameters:
      f_pwm        LEDC PWM frequency (Hz). Lower -> finer flow quantum (smoother low flow) but
                   longer per-period burst (less hydraulic smoothing -> more ripple). Sweep it.
      mains_hz     AC mains frequency (50 here).
      qcap0, slope full-duty droop-limited flow q_full(P) = max(0, qcap0 - slope*(P-1.9)).
      stroke_gain  scales per-stroke flow vs the full-duty extrapolation. 1.0 = strokes scale
                   linearly with fired-cycle count (a HYPOTHESIS for the uncharacterized low-duty
                   region; calibrate stroke_gain / the low-u curve from a machine low-duty sweep).
    """
    HALF_CYCLE_DEFAULT = 0.010  # 50 Hz -> 10 ms half-cycle

    def __init__(self, f_pwm=15.0, mains_hz=50.0, qcap0=7.26, qcap_slope=0.31,
                 stroke_gain=1.0):
        self.f_pwm = float(f_pwm)
        self.half_cycle_s = 0.5 / mains_hz
        self.N = max(1, int(round((1.0 / self.f_pwm) / self.half_cycle_s)))  # half-cycles/period
        self.qcap0 = qcap0
        self.qcap_slope = qcap_slope
        self.stroke_gain = stroke_gain
        self.phase = 0        # current half-cycle index within the PWM period
        self.on_hc = 0        # half-cycles commanded ON this period (set by set_duty)

    def q_full(self, P):
        return max(0.0, self.qcap0 - self.qcap_slope * (max(P, 0.0) - 1.9))

    def flow_quantum(self, P):
        return self.stroke_gain * self.q_full(P) / self.N

    def set_duty(self, u):
        u = 0.0 if u < 0.0 else (1.0 if u > 1.0 else u)
        self.on_hc = int(round(u * self.N))

    def average_flow(self, u, P):
        """Mean delivered flow over a PWM period for commanded duty u (use when the sim step
        dt >= the PWM period, e.g. DT=0.1 control-tick MC). Quantized to the achievable grid."""
        u = 0.0 if u < 0.0 else (1.0 if u > 1.0 else u)
        on = int(round(u * self.N))
        return (on / self.N) * self.stroke_gain * self.q_full(P)

    def step_halfcycle(self, P):
        """Exact per-half-cycle delivered flow (use for half-cycle-resolution sims, dt=half_cycle_s).
        Advances the internal PWM phase; call set_duty() when a new duty is commanded."""
        q = self.stroke_gain * self.q_full(P) if self.phase < self.on_hc else 0.0
        self.phase = (self.phase + 1) % self.N
        return q


class PuckPlant:
    """Time-varying nonlinear puck + hydraulic plant. Integrates true pressure P given the
    applied pump flow (the controller's delivered inflow). One step per dt."""
    def __init__(self, puck, rng, hot_visc_factor=1.0, dead_time_s=0.0, channeling=True,
                 plant_overrides=None, pump=None):
        self.p = puck
        self.rng = rng
        self.hot = hot_visc_factor
        self.channeling = channeling
        self.t = 0.0
        self.P = 0.1
        self.channel_mult = 1.0          # current channel bypass multiplier (>=1), decays to 1
        # dead time: delay the pump inflow reaching the puck volume. The FIFO length is sized from
        # the ACTUAL integration dt (see _ensure_deadtime), so the same plant is correct whether it
        # is stepped at the 100 ms control tick (dead_n=1 @65 ms) or sub-stepped at the 10 ms pump
        # half-cycle (dead_n=7 @65 ms). Storing dead_time_s (not a fixed dead_n) fixes the bug where
        # a 10 ms half-cycle run inherited a /0.1-sized buffer and got 10x too-short dead time.
        self.dead_time_s = max(0.0, dead_time_s)
        self.dead_n = max(0, int(round(self.dead_time_s / 0.1)))
        self.inflow_buf = [0.0] * (self.dead_n + 1)
        # optional zero-cross-quantized PWM/SSR pump (else the harness supplies flow directly)
        self.pump = pump
        # optional AFFINE pump params for step_control_tick (decoupled hires actuator; see method).
        self.pump_params = (plant_overrides or {}).get("pump_params", None)
        self._pump_phase = 0
        self.last_tick_pump_flow = 0.0
        # perturbable identified plant params (identification uncertainty)
        o = plant_overrides or {}
        self.opv_bar = o.get("opv_bar", P_OPV)
        self.C_floor = o.get("C_floor", 0.9)
        self.C_air = o.get("C_air", 5.1)
        self.C_tau = o.get("C_tau", 2.5)
        # Trapped-air chamber (drained/cold group): a Boyle air-spring ON TOP of the puck
        # compliance. air_fill_ml = trapped air volume at atmospheric (0 = bled/water-full = legacy).
        # Models the real cold-fill (~44-46 mL and 5.5-6.3 s to purge to OPV, FINDINGS S29) that the
        # exponential term alone under-models (~22 mL). MC-sampled over bled->drained. p0 = atmospheric
        # reference for the spring. C(P) contribution = d/dP of V0*p0/(p0+P) = V0*p0/(p0+P)^2.
        self.air_fill_ml = o.get("air_fill_ml", 0.0)
        self.air_p0 = o.get("air_p0", 1.0)
        # Independent BYPASS/LEAK conductance (mL/s/bar), on top of the puck. Models a gross channel,
        # a coarse/gusher "Allonge" grind, a bad seal, or a near-no-puck path -- a low-resistance route
        # that does NOT compact/wet with the puck. With a large bypass, full pump flow escapes and the
        # loop is physically pump-limited (cannot build pressure) regardless of the controller.
        # (Shot review 2026-08-28: real bad shot implied effective G ~2-4 mL/s/bar, far above the puck
        # range 0.05-0.65 -> reproduced here as a bypass leak.)
        self.bypass_G = o.get("bypass_G", 0.0)

    def step_duty_avg(self, duty, dt):
        """Advance by dt commanding a pump DUTY, realized through the PWM/SSR pump's PERIOD-AVERAGE
        flow (use when dt >= the PWM period, e.g. DT=0.1 control-tick sims). Requires self.pump."""
        return self.step(self.pump.average_flow(duty, self.P), dt)

    def step_duty_halfcycle(self, duty):
        """Advance by ONE mains half-cycle commanding a pump DUTY, realized exactly through the
        zero-cross SSR (use for half-cycle-resolution PWM studies). Requires self.pump. Call at the
        pump's half_cycle_s cadence; set the duty each control tick."""
        self.pump.set_duty(duty)
        return self.step(self.pump.step_halfcycle(self.P), self.pump.half_cycle_s)


    # --- compliance (two-regime air->water-full envelope, per-puck air scale, + trapped-air chamber) ---
    def C_of_P(self, P):
        Pc = max(P, 0.0)
        air = self.C_air * math.exp(-Pc / self.C_tau) * self.p.get("C_air_scale", 1.0)
        # trapped-air chamber (Boyle air-spring): dominant when the group is drained/cold.
        chamber = self.air_fill_ml * self.air_p0 / (self.air_p0 + Pc) ** 2
        return self.C_floor + air + chamber

    # --- instantaneous conductance G(t,P) with all effects ---
    def G_of(self, t, P):
        p = self.p
        G = p["G0"] * self.hot
        # (a) wetting/swelling: start looser (higher G), settle to nominal over tau_wet
        wet = 1.0 + (p["wet_start"] - 1.0) * math.exp(-t / p["tau_wet"])
        G *= wet
        # (b) compaction: fractional decline in G over time (resistance rise)
        G *= max(0.2, 1.0 - p["compaction_rate"] * t)
        # (c) late erosion: fractional recovery of G after erosion_start
        if t > p["erosion_start_s"]:
            G *= 1.0 + p["erosion_rate"] * (t - p["erosion_start_s"])
        # channeling bypass (multiplicative, >=1)
        G *= self.channel_mult
        # compaction nonlinearity: G_eff = G/(1+beta*P)
        G /= (1.0 + p["beta"] * max(P, 0.0))
        return G

    def outflow(self, t, P):
        G = self.G_of(t, P)
        return G * math.pow(max(P, 0.0), self.p["n"]) + self.bypass_G * max(P, 0.0)

    def opv_return(self, P, k=0.8):
        return k * max(P - self.opv_bar, 0.0)

    def _maybe_channel(self, dt):
        if not self.channeling:
            return
        # reseal decay toward 1.0
        self.channel_mult = 1.0 + (self.channel_mult - 1.0) * math.exp(-dt / self.p["channel_decay_s"])
        # hazard of a new channel event
        if self.rng.random() < self.p["channel_prob_per_s"] * dt:
            gain = self.rng.uniform(*self.p["channel_gain_range"])
            self.channel_mult = max(self.channel_mult, gain)

    def step_control_tick(self, duty, control_dt):
        """Advance the plant across ONE control tick (control_dt, e.g. 0.1 s) while realizing the
        commanded DUTY through a decoupled AFFINE pump map at the mains half-cycle cadence (10 ms).

        The REAL vibratory pump was characterized as an AFFINE map q = min(A*u + B, qcap(P))
        (that shape is why shot-18's commandable duty tracked a p_meas-dependent ceiling, max ~0.80);
        the ONLY intended plant<->controller mismatch is the identification error: an authority scale
        (stroke volume / hot viscosity / mains sag), an independently-perturbed droop qcap, and the
        physical PULSATION. The pulsation is modelled MEAN-PRESERVING: the tick's affine mean flow is
        concentrated into the `on` ON half-cycles of the PWM period (bursts) so the steady map stays
        affine while each burst/gap injects a real pressure wobble on TRUE P integrated through C(P).
        Because the PWM period (~66.7 ms @15 Hz) is non-integer-related to the 100 ms tick, the
        controller (one sample/tick) sees the 15 Hz-vs-10 Hz beat that the period-average path hides.

        Requires self.pump_params = {authority, A, B, qcap0, qcap_slope, N, half_cycle_s}."""
        pp = self.pump_params
        if pp is None:
            raise ValueError("step_control_tick requires pump_params (set via PuckPlant(pump_params=...))")
        A = pp["A"]; B = pp["B"]; auth = pp["authority"]
        qcap0 = pp["qcap0"]; qslope = pp["qcap_slope"]; N = pp["N"]; hc = pp["half_cycle_s"]
        on_hc = max(0, min(N, int(round(duty * N))))
        n = max(1, int(round(control_dt / hc)))
        delivered = 0.0
        for _ in range(n):
            P = self.P
            qcap_plant = max(0.0, qcap0 - qslope * (max(P, 0.0) - 1.9))
            q_mean = auth * max(0.0, min(A * duty + B, qcap_plant)) if duty > 0.0 else 0.0
            # mean-preserving burst: deliver the whole tick-mean during the ON half-cycles only.
            if on_hc <= 0:
                q = 0.0
            else:
                q = q_mean * (N / on_hc) if (self._pump_phase % N) < on_hc else 0.0
            self._pump_phase = (self._pump_phase + 1) % N
            delivered += q * hc
            self.step(q, hc)
        self.last_tick_pump_flow = delivered / (n * hc)
        return self.P

    def _ensure_deadtime(self, dt):
        """Resize the dead-time FIFO to match the integration dt actually in use (idempotent)."""
        n = max(0, int(round(self.dead_time_s / dt))) if dt > 1e-9 else 0
        if n != self.dead_n:
            self.dead_n = n
            self.inflow_buf = [0.0] * (n + 1)

    def step(self, pump_flow_ml_s, dt):
        """Advance the true plant by dt with the given delivered pump flow. Returns true P."""
        self._ensure_deadtime(dt)
        self._maybe_channel(dt)
        # dead time on inflow reaching the controlled volume
        self.inflow_buf.append(pump_flow_ml_s)
        q_in = self.inflow_buf.pop(0)
        q_puck = self.outflow(self.t, self.P)      # through the puck -> toward the cup
        q_opv = self.opv_return(self.P)            # recirculated back to the reservoir
        q_out = q_puck + q_opv
        C = self.C_of_P(self.P)
        self.P += (q_in - q_out) / C * dt
        if self.P < 0.0:
            self.P = 0.0
        self.t += dt
        # expose per-step flows for the volume model (true puck-through vs OPV return)
        self.last_q_in = q_in
        self.last_q_puck = q_puck
        self.last_q_opv = q_opv
        return self.P

    # diagnostics
    def true_G(self):
        return self.G_of(self.t, self.P)


# quick self-test / illustration
if __name__ == "__main__":
    import json
    rng = random.Random(1)
    puck = sample_puck(rng)
    plant = PuckPlant(puck, rng, dead_time_s=0.08)
    # open-loop: hold a fixed pump flow, watch pressure + resistance evolve
    rows = []
    for k in range(300):
        P = plant.step(2.0, 0.1)   # 2 mL/s constant inflow
        if k % 30 == 0:
            rows.append({"t": round(plant.t,1), "P": round(P,2),
                         "G": round(plant.true_G(),3), "C": round(plant.C_of_P(P),2),
                         "channel": round(plant.channel_mult,2)})
    print("sampled puck G0=%.3f beta=%.3f C_air_scale=%.2f" %
          (puck["G0"], puck["beta"], puck["C_air_scale"]))
    print(json.dumps(rows, indent=2))
