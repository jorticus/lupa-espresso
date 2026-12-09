"""approach_windup.py -- exercise the APPROACH anti-windup (cascade-settle-overshoot, S52z).

The built-in shot charges open-loop to 4 bar then regulates STRAIGHT to the brew target. While the system
is still filling the air regime (4-8 bar) the measured pressure LAGS the reference, so the outer integrator
winds up and overshoots when the plant finally stiffens (the ~3 s settle-in ride to ~11 bar seen on the
real shot shot_cascade_20260909). The approach anti-windup clamps the integrator to a small bound while
the ref->pm gap is large -- but only for the first approach_max_s of a CONTINUOUS gap, so a legitimately
slow/permeable puck (which stays below the ref for a long time and NEEDS integral to reach target) is NOT
latched under-driving.

Two scenarios, each fix ON vs OFF:
  1. OVERSHOOT shot (heavy air, fitted to shot_cascade_20260909): the fix must REDUCE the peak.
  2. LOOSE/permeable puck (G0=0.55, high authority): the fix must NOT latch it below target (no regression).
"""
import random
try:
    from ..plant.puck_plant import PuckPlant
    from ..plant.profile_sim import make_puck
    from ..controller.cascade_controller_ref import CascadeController
except ImportError:
    from tools.sim_toolkit.plant.puck_plant import PuckPlant
    from tools.sim_toolkit.plant.profile_sim import make_puck
    from tools.sim_toolkit.controller.cascade_controller_ref import CascadeController

DT = 0.1


def _shot(air_fill, G0, auth, cmd, approach_max_s, n=400, seed=1):
    rng = random.Random(seed)
    pp = {"authority": auth, "A": 5.02, "B": 1.64, "qcap0": 7.26, "qcap_slope": 0.31,
          "N": 7, "half_cycle_s": 0.01}
    plant = PuckPlant(make_puck(rng, G0), rng, dead_time_s=0.065, channeling=False,
                      plant_overrides={"air_fill_ml": air_fill, "C_floor": 0.19, "C_air": 0.3,
                                       "pump_params": pp})
    plant.P = 0.72
    c = CascadeController(approach_max_s=approach_max_s); c.reset(plant.P)
    P = plant.P; qprev = 0.0; fh = []; handed = False; t0 = None; peak = 0.0; late = []
    for k in range(n):
        t = k * DT
        pm = max(0.0, P + rng.gauss(0, 0.03))
        qr = max(0.0, qprev + rng.gauss(0, 1.3)); fh.append(qr); fh = fh[-5:]; qm = sum(fh) / len(fh)
        if not handed:
            duty = 1.0
            if pm >= 4.0 or t >= 8: c.handoff(pm, duty, qm); c.disarmPreinfusion(); handed = True; t0 = t
        else:
            duty = c.tick(cmd, pm, qm, DT)
            if pm > peak: peak = pm
            if t - t0 >= 11: late.append(P)
        P = plant.step_control_tick(duty, DT); qprev = plant.last_tick_pump_flow
    mean_late = sum(late) / len(late) if late else 0.0
    return dict(peak=round(peak, 2), mean_late=round(mean_late, 2))


def scenarios():
    return dict(
        overshoot_on=_shot(40.0, 0.18, 0.45, 10.0, 4.0),   # fix ON (default)
        overshoot_off=_shot(40.0, 0.18, 0.45, 10.0, 0.0),  # fix OFF (approach_max_s=0 -> never clamps)
        loose_on=_shot(8.0, 0.55, 0.70, 8.0, 4.0),         # loose puck, fix ON: must still reach ~target
        loose_off=_shot(8.0, 0.55, 0.70, 8.0, 0.0),
    )


if __name__ == "__main__":
    s = scenarios()
    print("=== Approach anti-windup ===")
    print(f"  overshoot shot: peak ON {s['overshoot_on']['peak']}  vs OFF {s['overshoot_off']['peak']}")
    print(f"  loose puck:     mean_late ON {s['loose_on']['mean_late']}  vs OFF {s['loose_off']['mean_late']}")
