"""channel_backoff.py -- exercise the cascade channeling-backoff feature (feature-channeling-backoff).

The backoff is DEFAULT OFF (chan_backoff_frac=0). When enabled it triggers on a SUSTAINED conductance
rise (G_hat climbing well above its slow 8 s baseline = the puck loosening/channeling) and gently caps
the flow at a fraction of the baseline sustaining flow so the puck can reseal. It only reduces the flow
limit (never the reference -> S52e-safe), is bounded, and floored at the min stable continuous flow.

This harness returns, for a strong-channeling shot and a normal shot, the number of ticks the backoff was
active and the mean puck-through flow -- so the regression gate can assert: frac=0 is inert, frac>0
engages ONLY on sustained channeling (never on a normal shot), and it reduces channel extraction.
"""
import random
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


def run(frac, seed=3, G0=0.25, auth=0.85, channeling=True):
    rng = random.Random(seed)
    pp = {"authority": auth, "A": 5.02, "B": 1.64, "qcap0": 7.26, "qcap_slope": 0.31,
          "N": 7, "half_cycle_s": 0.01}
    puck = make_puck(rng, G0)
    if channeling:
        puck["channel_prob_per_s"] = 1.2
        puck["channel_gain_range"] = (2.5, 4.5)
        puck["channel_decay_s"] = 2.5
    plant = PuckPlant(puck, rng, dead_time_s=0.065, channeling=channeling,
                      plant_overrides={"air_fill_ml": 8.0, "C_floor": 0.19, "C_air": 0.3,
                                       "pump_params": pp})
    plant.P = 0.72
    c = CascadeController(chan_backoff_frac=frac); c.reset(plant.P)
    P = plant.P; qprev = 0.0; fh = []; handed = False; t0 = None; pf = []; bt = 0
    for k in range(400):
        t = k * DT
        pm = max(0.0, P + rng.gauss(0, 0.03))
        qr = max(0.0, qprev + rng.gauss(0, 1.3)); fh.append(qr); fh = fh[-5:]; qm = sum(fh) / len(fh)
        if not handed:
            duty = 1.0
            if pm >= 0.5 or t >= 6: c.handoff(pm, duty, qm); handed = True; t0 = t
        else:
            duty = c.tick(9.0, pm, qm, DT)
            if t - t0 >= 8:
                pf.append(plant.last_q_puck)
                if c.chan_backoff_active: bt += 1
        P = plant.step_control_tick(duty, DT); qprev = plant.last_tick_pump_flow
    return dict(mean_puck_flow=st.mean(pf) if pf else 0.0, backoff_ticks=bt)


def scenarios():
    return dict(
        channel_off=run(0.0),                       # channeling shot, feature OFF (baseline)
        channel_on=run(0.4),                        # channeling shot, feature ON
        normal_on=run(0.4, seed=5, channeling=False),  # NORMAL shot, feature ON (must stay inert)
    )


if __name__ == "__main__":
    s = scenarios()
    print("=== Cascade channeling backoff ===")
    print(f"  strong-channel OFF: {s['channel_off']}")
    print(f"  strong-channel ON : {s['channel_on']}")
    print(f"  normal        ON : {s['normal_on']}")
    print(f"  flow reduction: {s['channel_off']['mean_puck_flow'] - s['channel_on']['mean_puck_flow']:.3f} mL/s")
