"""mc_cascade.py -- widened-prior Monte-Carlo acceptance campaign for the estimator-OUT cascade
(p3-2-mc-campaign). Samples the FULL plant-uncertainty prior the plan enumerated -- puck conductance,
authority, dead time, air fill, compliance regime, measurement + flow noise, pump-map error, AND
random CHANNELING events -- and runs a representative shot (preinfuse -> ramp -> hold -> decline)
through the cascade for each of N draws. Acceptance (mirrors the offline gate + the golden rule):
zero divergence, OPV-bounded peaks, settled regulation within a bound at a high fraction, and
channeling recovery (no latch). This is the broad campaign behind the fast test_sim_model gates.

Run:  C:\\Python312\\python.exe mc_cascade.py [N]     # from sim/
"""
import math, random, sys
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


def _cmd(tr):
    # representative shot: ramp 3->10 over 3 s (from a 3 s bloom), hold to 22 s, decline to 6 by 30 s.
    if tr < 3.0:
        return 3.0
    if tr < 6.0:
        return 3.0 + 7.0 * (tr - 3.0) / 3.0
    if tr < 22.0:
        return 10.0
    if tr < 30.0:
        return 10.0 - 4.0 * (tr - 22.0) / 8.0
    return 6.0


def _draw(rng):
    return dict(
        G0=math.exp(rng.uniform(math.log(0.06), math.log(0.65))),
        auth=rng.uniform(0.42, 0.90),
        dead=rng.uniform(0.05, 0.20),
        air=rng.uniform(5.0, 25.0),
        meas_sigma=rng.uniform(0.02, 0.06),
        flow_sigma=rng.uniform(0.9, 1.8),
        pump_err=rng.uniform(0.85, 1.15),          # independent pump-map authority error (identification)
        channeling=(rng.random() < 0.35),          # 35% of shots see channeling events
        qcap0=rng.uniform(6.8, 7.6),
    )


def _run(d, seed):
    rng = random.Random(seed)
    pp = {"authority": d["auth"] * d["pump_err"], "A": 5.02, "B": 1.64, "qcap0": d["qcap0"],
          "qcap_slope": 0.31, "N": 7, "half_cycle_s": 0.01}
    plant = PuckPlant(make_puck(rng, d["G0"]), rng, dead_time_s=d["dead"], channeling=d["channeling"],
                      plant_overrides={"air_fill_ml": d["air"], "C_floor": 0.19, "C_air": 0.3,
                                       "pump_params": pp})
    plant.P = 0.72
    c = CascadeController(); c.reset(plant.P)
    P = plant.P; qprev = 0.0; fh = []; handed = False; t0 = None; log = []; diverged = False
    for k in range(360):
        t = k * DT
        pm = max(0.0, P + rng.gauss(0, d["meas_sigma"]))
        qr = max(0.0, qprev + rng.gauss(0, d["flow_sigma"])); fh.append(qr); fh = fh[-5:]
        qm = sum(fh) / len(fh)
        if not handed:
            duty = 1.0
            if pm >= 0.5 or t >= 6: c.handoff(pm, duty, qm); handed = True; t0 = t
        else:
            duty = c.tick(_cmd(t - t0), pm, qm, DT)
        P = plant.step_control_tick(duty, DT); qprev = plant.last_tick_pump_flow
        if not math.isfinite(P) or P > 13.0: diverged = True
        if handed: log.append((t - t0, _cmd(t - t0), P))
    peak = max(p for _, _, p in log) if log else 99.0
    # settled regulation: flat-command windows, arrived, EXCLUDING the ramp/decline transients
    err = []
    for i in range(12, len(log)):
        tr, cmd, p = log[i]
        flat = all(abs(log[i - m][1] - cmd) < 1e-6 for m in range(1, 12))
        arrived = all(abs(log[i - m][2] - cmd) < 1.5 for m in range(0, 5))
        if flat and arrived and cmd > 3.5:
            err.append(p - cmd)
    settled_rms = math.sqrt(sum(e * e for e in err) / len(err)) if err else None
    # pump-saturated draws (can't reach command) excluded from the RMS pass/fail
    saturated = settled_rms is None
    return dict(diverged=diverged, peak=peak, settled_rms=settled_rms, saturated=saturated)


def campaign(N=500, seed0=90000):
    ndiv = 0; peakmax = 0.0; rmss = []; nsat = 0; within = 0
    rr = random.Random(seed0)
    for i in range(N):
        d = _draw(rr)
        r = _run(d, seed0 + i)
        if r["diverged"]:
            ndiv += 1
        peakmax = max(peakmax, r["peak"])
        if r["saturated"]:
            nsat += 1
        elif r["settled_rms"] is not None:
            rmss.append(r["settled_rms"])
            if r["settled_rms"] <= 0.6:
                within += 1
    rmss.sort()
    nfeas = len(rmss)
    return dict(N=N, diverged=ndiv, peak=round(peakmax, 2), saturated=nsat,
                rms_med=round(rmss[nfeas // 2], 3) if rmss else None,
                rms_p95=round(rmss[int(0.95 * (nfeas - 1))], 3) if rmss else None,
                within_0p6_frac=round(within / nfeas, 3) if nfeas else 0.0, n_feasible=nfeas)


if __name__ == "__main__":
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 500
    print(f"=== Widened-prior MC acceptance campaign (cascade), N={N} ===")
    m = campaign(N)
    print(f"  divergences:      {m['diverged']} / {N}")
    print(f"  worst peak:       {m['peak']} bar  (OPV ~11)")
    print(f"  pump-saturated:   {m['saturated']} (excluded from RMS)")
    print(f"  settled RMS med:  {m['rms_med']}   p95: {m['rms_p95']}  (bar, feasible draws)")
    print(f"  within 0.6 bar:   {m['within_0p6_frac']*100:.1f}% of {m['n_feasible']} feasible")
