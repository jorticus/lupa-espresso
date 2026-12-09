"""cascade_profiles.py -- run the 5 firmware brew profiles (BrewProfiles.cpp) through the estimator-OUT
CascadeController instead of the incumbent PressureController, to answer: DO the named profiles work if
the cascade drives them? (They currently do NOT -- BrewMode::DynamicProfile routes to the incumbent; the
cascade is only used for the built-in AdaptiveCascade shot. This is the offline pre-validation for a
future firmware profile-migration.)

Mirrors profile_sim.py's stage machine + closed-loop convention exactly, but:
  * pressure stages -> cascade.tick(pcmd, p_meas, q_meas, DT)
  * flow stages     -> cascade.tickFlow(q_cmd, p_meas, q_meas, ceiling, DT)  (native flow + ceiling)
  * NO in-band overshoot/safety hard-cut (the cascade has SOLE authority in firmware 1.0.242; only a
    catastrophic OPV backstop at 11.5 applies).

Run:  C:\\Python312\\python.exe cascade_profiles.py     # from sim/
"""
import math, random, statistics as st
try:
    from ..plant.puck_plant import PuckPlant
    from ..plant.profile_sim import make_puck, PROFILES, DT
    from ..controller.cascade_controller_ref import CascadeController
except ImportError:
    from tools.sim_toolkit.plant.puck_plant import PuckPlant
    from tools.sim_toolkit.plant.profile_sim import make_puck, PROFILES, DT
    from tools.sim_toolkit.controller.cascade_controller_ref import CascadeController

CEILING = 9.5
OPV_BACKSTOP = 11.5


def run_profile(stages, G0, seed=1, air_fill_ml=8.0, authority=1.0, max_t=45.0):
    rng = random.Random(seed)
    pp = {"authority": authority, "A": 5.02, "B": 1.64, "qcap0": 7.26, "qcap_slope": 0.31,
          "N": 7, "half_cycle_s": 0.01}
    plant = PuckPlant(make_puck(rng, G0), rng, dead_time_s=0.09, channeling=False,
                      plant_overrides={"air_fill_ml": air_fill_ml, "C_floor": 0.19, "C_air": 0.3,
                                       "pump_params": pp})
    plant.P = 0.1
    c = CascadeController(); c.reset(plant.P)
    P = plant.P; q_in_prev = 0.0; fh = []
    si = 0; stage_target = {"mode": "P", "target": 3.0}; ramp_val = None; prev_setp = 3.0
    handed = False; t0 = None; submode_prev = "P"; ended = False; log = []
    switch_bumps = []; prev_duty = None
    n = int(max_t / DT)
    for k in range(n):
        t = k * DT
        p_meas = max(0.0, P + rng.gauss(0.0, 0.03))
        q_raw = max(0.0, q_in_prev + rng.gauss(0.0, 1.3)); fh.append(q_raw); fh = fh[-5:]
        q_meas = sum(fh) / len(fh)
        if not handed:
            duty = 1.0
            if p_meas >= 0.5 or t >= 6.0:
                c.handoff(p_meas, duty, q_meas); handed = True; t0 = t
        else:
            tp = t - t0
            adv = True
            while adv and si < len(stages):
                s = stages[si]; adv = False; op = s["op"]
                if op == "set":
                    # PROFILE-SEQUENCER flow-limit trigger (S52l): on a large upward SetPressure STEP
                    # into a much-lower measured pressure (e.g. Bloom post-soak), re-arm the cascade's
                    # one-way flow-limited preinfusion so it ramps up gently. The sequencer knows the
                    # stage semantics, so the CONTROLLER stays estimator-out (no coupled ceiling).
                    if s["mode"] == "P" and s["target"] - prev_setp > 1.5 and (s["target"] - p_meas) > 2.0:
                        c.armPreinfusion()
                    prev_setp = s["target"] if s["mode"] == "P" else prev_setp
                    stage_target = {"mode": s["mode"], "target": s["target"]}; ramp_val = None; si += 1; adv = True
                elif op == "off":
                    stage_target = {"mode": "P", "target": 0.0}; si += 1; adv = True
                elif op == "ramp":
                    if ramp_val is None:
                        ramp_val = stage_target["target"] if stage_target["mode"] == "P" else P
                    done = (s["rate"] > 0 and ramp_val >= s["target"]) or (s["rate"] < 0 and ramp_val <= s["target"])
                    if done:
                        stage_target = {"mode": "P", "target": s["target"]}; ramp_val = None; si += 1; adv = True
                    else:
                        ramp_val += s["rate"] * DT; stage_target = {"mode": "P", "target": ramp_val}
                elif op == "wait":
                    if tp >= s["t"]: si += 1; adv = True
                elif op == "cond":
                    if s["fn"](p_meas, q_meas): si += 1; adv = True
                elif op == "end":
                    ended = True; si += 1; adv = True
            if stage_target["mode"] == "P":
                pcmd = max(0.0, stage_target["target"])
                if pcmd <= 0.05:
                    duty = 0.0   # PumpOff soak
                else:
                    duty = c.tick(pcmd, p_meas, q_meas, DT)
                if submode_prev == "Q" and prev_duty is not None:
                    switch_bumps.append(abs(duty - prev_duty))
                submode_prev = "P"
            else:
                q_cmd = stage_target["target"]
                duty = c.tickFlow(q_cmd, p_meas, q_meas, CEILING, DT)
                if submode_prev == "P" and prev_duty is not None:
                    switch_bumps.append(abs(duty - prev_duty))
                submode_prev = "Q"
            # cascade has SOLE authority: only a catastrophic OPV backstop, no in-band relay
            if P > OPV_BACKSTOP:
                duty = 0.0
            prev_duty = duty
        P = plant.step_control_tick(duty, DT); q_in_prev = plant.last_tick_pump_flow
        if not math.isfinite(P) or P > 20:
            return None
        tgt_p = stage_target["target"] if stage_target["mode"] == "P" else None
        log.append((t - (t0 or 0), tgt_p, P, stage_target["mode"], duty))
        if ended:
            break
    return log, switch_bumps


def summarize(name, stages, g0_lo, g0_hi, n=16):
    peaks = []; rmss = []; divs = 0; bumps = []
    for i in range(n):
        G0 = math.exp(random.Random(100 + i).uniform(math.log(g0_lo), math.log(g0_hi)))
        auth = 0.55 + 0.3 * ((i % 4) / 3.0)
        res = run_profile(stages, G0, seed=200 + i, authority=auth)
        if res is None:
            divs += 1; continue
        lg, sb = res
        peaks.append(max(x[2] for x in lg))
        bumps.extend(sb)
        perr = []
        for j in range(15, len(lg)):
            if lg[j][3] != "P" or not lg[j][1] or lg[j][1] <= 0.3:
                continue
            if all(lg[j-m][3] == "P" and lg[j-m][1] == lg[j][1] for m in range(1, 12)) \
                    and all(abs(lg[j-m][2] - lg[j][1]) < 1.5 for m in range(0, 5)):
                perr.append(lg[j][2] - lg[j][1])
        if perr:
            rmss.append(math.sqrt(sum(e*e for e in perr) / len(perr)))
    return dict(profile=name, n=n, diverged=divs,
                peak=round(max(peaks), 2) if peaks else None,
                settled_rms=round(st.median(rmss), 3) if rmss else None,
                max_pq_bump=round(max(bumps), 3) if bumps else 0.0)


# Each profile is designed for a GRIND RANGE; validate on realistic pucks (an Allonge filter grind is
# coarse/high-G, not a ristretto). A profile run on a wildly mismatched grind is a user error and is
# mechanically OPV-bounded on the machine anyway.
PROFILE_G0 = {
    "Londinium": (0.12, 0.40),   # espresso 1:2
    "Bloom":     (0.10, 0.35),   # finer 1:2
    "Declining": (0.12, 0.40),   # dark 1:2
    "Slayer":    (0.12, 0.40),   # 1:2-1:3
    "Allonge":   (0.25, 0.50),   # filter style, coarser -> higher conductance
}


def campaign(n=12):
    """Run all 5 profiles through the cascade (sequencer-triggered armPreinfusion) on realistic grinds.
    Returns {profile: summary}. Used by test_sim_model as the cascade-profiles regression gate."""
    return {name: summarize(name, PROFILES[name], *PROFILE_G0[name], n=n) for name in PROFILES}


if __name__ == "__main__":
    print("=== 5 firmware profiles through the CascadeController (realistic per-profile grinds) ===\n")
    print(f"{'profile':11s} {'peak':>6s} {'settledRMS':>11s} {'maxP<->Qbump':>13s} {'diverged':>9s}")
    for name, stages in PROFILES.items():
        lo, hi = PROFILE_G0[name]
        r = summarize(name, stages, lo, hi)
        flag = "  <-- DIVERGES" if r["diverged"] else ("  <-- OPV" if (r["peak"] or 0) > 11.05 else "")
        print(f"{name:11s} {str(r['peak']):>6s} {str(r['settled_rms']):>11s} "
              f"{r['max_pq_bump']:>13.3f} {r['diverged']:>9d}{flag}")
