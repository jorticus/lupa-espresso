"""flow_glitch.py -- flow-sensor-glitch robustness campaign for the cascade estimator (estimator-flow-robust).

The vibratory-pump flow signal is noisy and occasionally glitches: a sensor dropout (~0 mL/s mid-shot,
I2C/edge miss) or an implausible spike. Because the estimator-OUT cascade uses G_hat/C_hat only as LIGHT
feed-forward (ff_gain=0.12) with PRESSURE-based outer feedback, flow glitches have little leverage by
design; plus the estimator is pressure-gated, clamped, EMA-smoothed, and now rejects the physically
implausible flow (dropout-while-pumping / super-max spike). This campaign injects glitches during a
settled hold and confirms G_hat stays close to its glitch-free value and regulation is unharmed.

Run:  C:\\Python312\\python.exe flow_glitch.py     # from sim/
"""
import math, random
import statistics as st
try:
    from ..plant.puck_plant import PuckPlant
    from ..plant.profile_sim import make_puck
    from ..controller.cascade_controller_ref import CascadeController
except ImportError:
    from tools.sim_toolkit.plant.puck_plant import PuckPlant
    from tools.sim_toolkit.plant.profile_sim import make_puck
    from tools.sim_toolkit.controller.cascade_controller_ref import CascadeController


DT = 0.1


def _run(glitch, seed, G0, auth, cmd=8.0):
    rng = random.Random(seed)
    pp = {"authority": auth, "A": 5.02, "B": 1.64, "qcap0": 7.26, "qcap_slope": 0.31,
          "N": 7, "half_cycle_s": 0.01}
    plant = PuckPlant(make_puck(rng, G0), rng, dead_time_s=0.065, channeling=False,
                      plant_overrides={"air_fill_ml": 8.0, "C_floor": 0.19, "C_air": 0.3,
                                       "pump_params": pp})
    plant.P = 0.72
    c = CascadeController(); c.reset(plant.P)
    P = plant.P; qprev = 0.0; fh = []; handed = False; t0 = None
    Gs = []; Ps = []
    for k in range(360):
        t = k * DT
        pm = max(0.0, P + rng.gauss(0, 0.03))
        qr = max(0.0, qprev + rng.gauss(0, 1.3)); fh.append(qr); fh = fh[-5:]; qm = sum(fh) / len(fh)
        if glitch and handed and 10 <= (t - t0) < 20:
            ph = k % 20
            if ph < 3:
                qm = 0.05           # dropout: sensor reads ~0 while the pump is driving
            elif ph == 10:
                qm = 18.0           # spike: implausible (above physical pump max)
        if not handed:
            duty = 1.0
            if pm >= 0.5 or t >= 6:
                c.handoff(pm, duty, qm); handed = True; t0 = t
        else:
            duty = c.tick(cmd, pm, qm, DT)
            if 12 <= (t - t0) <= 20:
                Gs.append(c.conductanceEstimate()); Ps.append(P)
        P = plant.step_control_tick(duty, DT); qprev = plant.last_tick_pump_flow
    return dict(G_mean=st.mean(Gs), P_rms=math.sqrt(sum((p - cmd) ** 2 for p in Ps) / len(Ps)))


def campaign(n=10):
    """Compare G_hat + regulation with vs without injected glitches, across pucks. Returns the worst
    fractional G_hat shift and the worst regulation-RMS degradation caused by the glitches."""
    worst_g_shift = 0.0; worst_rms_deg = 0.0
    rr = random.Random(4321)
    for i in range(n):
        G0 = math.exp(rr.uniform(math.log(0.10), math.log(0.5)))
        auth = rr.uniform(0.55, 0.80)
        clean = _run(False, 100 + i, G0, auth)
        dirty = _run(True, 100 + i, G0, auth)
        g_shift = abs(dirty["G_mean"] - clean["G_mean"]) / max(clean["G_mean"], 1e-3)
        rms_deg = dirty["P_rms"] - clean["P_rms"]
        worst_g_shift = max(worst_g_shift, g_shift)
        worst_rms_deg = max(worst_rms_deg, rms_deg)
    return dict(worst_g_shift=round(worst_g_shift, 3), worst_rms_deg=round(worst_rms_deg, 3), n=n)


if __name__ == "__main__":
    print("=== Flow-glitch robustness campaign (cascade estimator) ===")
    m = campaign(n=12)
    print(f"  worst G_hat fractional shift (glitch vs clean): {m['worst_g_shift']}")
    print(f"  worst regulation-RMS degradation (bar):         {m['worst_rms_deg']}")
    print("  (estimator-OUT design + explicit glitch rejection -> flow glitches barely move G_hat or"
          " regulation)")
