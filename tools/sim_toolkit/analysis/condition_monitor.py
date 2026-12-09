"""condition_monitor.py -- exercise the cascade abnormal-condition observer (supervisor-condition-monitor).

Drives the plant into each abnormal condition and returns the cascade's conditionCode() classification.
Pure observer: the controller takes NO action on the code; BrewControl/telemetry may debounce + display
it (e.g. warn the operator of a no-puck / blocked / channeling shot).
"""
import random
from collections import Counter
try:
    from ..plant.puck_plant import PuckPlant
    from ..plant.profile_sim import make_puck
    from ..controller.cascade_controller_ref import CascadeController
except ImportError:
    from tools.sim_toolkit.plant.puck_plant import PuckPlant
    from tools.sim_toolkit.plant.profile_sim import make_puck
    from tools.sim_toolkit.controller.cascade_controller_ref import CascadeController

DT = 0.1


def classify(G0, auth, cmd, channeling=False, seed=1):
    rng = random.Random(seed)
    pp = {"authority": auth, "A": 5.02, "B": 1.64, "qcap0": 7.26, "qcap_slope": 0.31,
          "N": 7, "half_cycle_s": 0.01}
    plant = PuckPlant(make_puck(rng, G0), rng, dead_time_s=0.065, channeling=channeling,
                      plant_overrides={"air_fill_ml": 8.0, "C_floor": 0.19, "C_air": 0.3,
                                       "pump_params": pp})
    plant.P = 0.72
    c = CascadeController(); c.reset(plant.P)
    P = plant.P; qprev = 0.0; fh = []; handed = False; t0 = None; codes = []
    for k in range(360):
        t = k * DT
        pm = max(0.0, P + rng.gauss(0, 0.03))
        qr = max(0.0, qprev + rng.gauss(0, 1.3)); fh.append(qr); fh = fh[-5:]; qm = sum(fh) / len(fh)
        if not handed:
            duty = 1.0
            if pm >= 0.5 or t >= 6: c.handoff(pm, duty, qm); handed = True; t0 = t
        else:
            duty = c.tick(cmd, pm, qm, DT)
            if t - t0 >= 12:
                codes.append(c.conditionCode())
        P = plant.step_control_tick(duty, DT); qprev = plant.last_tick_pump_flow
    return Counter(codes).most_common(1)[0][0] if codes else -1


def scenarios():
    return dict(
        normal=classify(0.30, 0.60, 8.0),
        no_puck=classify(8.0, 0.90, 8.0),      # hugely permeable -> pressure never builds
        blocked=classify(0.02, 0.90, 11.0),    # near-blind tight puck -> pegs OPV at low flow
    )


if __name__ == "__main__":
    names = {0: "NORMAL", 1: "NO_PUCK", 2: "BLOCKED", 3: "CHANNELING", -1: "?"}
    print("=== Cascade abnormal-condition monitor ===")
    for k, v in scenarios().items():
        print(f"  {k:10s} -> {names[v]}")
