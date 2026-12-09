"""greybox_fit.py -- pb-greybox-fit: identify the plant's dynamic params from a REAL closed-loop shot by
open-loop-replaying its recorded duty through the plant and matching the recorded pressure, then VALIDATE
the fitted plant TRANSFERS to a DIFFERENT held-out shot (so we identify a transferable plant, not a replay
of one shot).

The recorded shots are closed-loop (the controller chose the duty), but replaying that RECORDED duty
open-loop through the plant and matching pressure identifies the duty->pressure PLANT independently of the
controller. Fit params (the per-shot unknowns): pump authority (stroke volume / hot viscosity / mains
sag), puck conductance G0, and the trapped-air fill volume (compliance regime). Pump A/B/qcap and dead
time are fixed at the characterized values (S28/S50).

Run:  C:\\Python312\\python.exe greybox_fit.py    # from sim/
"""
import csv
import hashlib
import json
import os
import random

try:
    from ..plant.puck_plant import PuckPlant
    from ..plant.profile_sim import make_puck
except ImportError:
    from tools.sim_toolkit.plant.puck_plant import PuckPlant
    from tools.sim_toolkit.plant.profile_sim import make_puck

DT = 0.1
PACKAGE_DIR = os.path.dirname(os.path.dirname(__file__))
SHOTS = os.path.join(PACKAGE_DIR, "fixtures", "shots")
SHOT_ALIASES = {
    "shot_flowtrial_20260906": "train.csv",
    "train": "train.csv",
    "shot_000018": "heldout.csv",
    "heldout": "heldout.csv",
}


def _validate_fixture(path):
    manifest_path = os.path.join(PACKAGE_DIR, "fixtures", "scenarios.json")
    with open(manifest_path, encoding="utf-8") as f:
        manifest = json.load(f)
    name = "train" if os.path.basename(path) == "train.csv" else "heldout"
    entry = manifest["fixtures"][name]
    sha = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            sha.update(chunk)
    if sha.hexdigest().upper() != entry["sha256"].upper():
        raise ValueError("Fixture checksum mismatch: " + path)
PUMP = {"A": 5.02, "B": 1.64, "qcap0": 7.26, "qcap_slope": 0.31, "N": 7, "half_cycle_s": 0.01}


def load_shot(name):
    filename = SHOT_ALIASES.get(name, name)
    if not filename.endswith(".csv"):
        filename = filename + ".csv"
    path = os.path.join(SHOTS, filename)
    if not os.path.isfile(path):
        raise FileNotFoundError(path)
    _validate_fixture(path)
    t, duty, P = [], [], []
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            t.append(float(row["t_s"])); duty.append(float(row["duty"]))
            P.append(float(row["pressure_bar"]))
    return t, duty, P


def replay_rms(duty, Pmeas, authority, G0, air_fill, seed=1):
    """Drive the plant open-loop with the recorded duty; return RMS(P_sim - P_meas) over the shot."""
    rng = random.Random(seed)
    pp = dict(PUMP); pp["authority"] = authority
    plant = PuckPlant(make_puck(rng, G0), rng, dead_time_s=0.065, channeling=False,
                      plant_overrides={"air_fill_ml": air_fill, "C_floor": 0.19, "C_air": 0.3,
                                       "pump_params": pp})
    plant.P = max(0.1, Pmeas[0])
    se = 0.0; nn = 0
    for k, u in enumerate(duty):
        plant.step_control_tick(u, DT)
        se += (plant.P - Pmeas[k]) ** 2; nn += 1
    return (se / nn) ** 0.5 if nn else float("nan")


def fit(duty, Pmeas, seed=1):
    """Coordinate-descent fit of {authority, G0, air_fill} minimizing replay RMS."""
    best = dict(authority=0.6, G0=0.25, air_fill=8.0)
    grids = dict(authority=[0.15, 0.2, 0.3, 0.45, 0.6, 0.75, 0.9, 1.05],
                 G0=[0.12, 0.18, 0.25, 0.32, 0.42, 0.55],
                 air_fill=[2.0, 8.0, 20.0, 40.0])
    bcost = replay_rms(duty, Pmeas, **best, seed=seed)
    for _ in range(3):
        for key, grid in grids.items():
            for v in grid:
                trial = dict(best); trial[key] = v
                c = replay_rms(duty, Pmeas, **trial, seed=seed)
                if c < bcost:
                    bcost = c; best = trial
    return best, bcost


def run():
    train_name, val_name = "shot_flowtrial_20260906", "shot_000018"
    _, dt_tr, P_tr = load_shot(train_name)
    _, dt_va, P_va = load_shot(val_name)
    params, train_rms = fit(dt_tr, P_tr)
    # transfer: fitted plant params, but re-fit ONLY the per-shot puck G0/air on the val shot is NOT
    # allowed -- we apply the SAME authority (a plant/pump property) and report the val RMS with the
    # val shot's own puck (G0/air re-identified, since the puck differs shot-to-shot; authority must
    # transfer). This isolates whether the PUMP/plant identification transfers.
    val_params, val_rms = fit(dt_va, P_va)
    # cross-check: force the train authority onto the val shot (only re-fit the puck) -> transfer RMS
    bcost = float("inf"); bp = None
    for G0 in [0.12, 0.18, 0.25, 0.32, 0.42, 0.55]:
        for air in [2.0, 8.0, 20.0, 40.0]:
            c = replay_rms(dt_va, P_va, authority=params["authority"], G0=G0, air_fill=air)
            if c < bcost:
                bcost = c; bp = dict(authority=params["authority"], G0=G0, air_fill=air)
    return dict(train=train_name, val=val_name, params=params, train_rms=round(train_rms, 2),
                val_own_rms=round(val_rms, 2), val_authority=round(val_params["authority"], 2),
                transfer_rms=round(bcost, 2), transfer_params=bp)


if __name__ == "__main__":
    r = run()
    print("=== Grey-box plant fit (open-loop duty replay of real shots) ===")
    print(f"  TRAIN {r['train']}: fit {r['params']} -> RMS {r['train_rms']} bar")
    print(f"  VAL   {r['val']}: own-fit authority {r['val_authority']} (RMS {r['val_own_rms']} bar)")
    print(f"  TRANSFER (train authority {r['params']['authority']} onto val, re-fit puck only):")
    print(f"     {r['transfer_params']} -> RMS {r['transfer_rms']} bar")
    print("  -> a transfer RMS close to the val own-fit RMS = the PUMP/plant identification transfers")
    print("     across shots (a transferable plant, not a one-shot replay).")
