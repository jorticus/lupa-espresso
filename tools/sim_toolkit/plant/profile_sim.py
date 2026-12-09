"""Firmware profile-stage definitions and puck fixtures used by the cascade."""

import math
import random

try:
    from .puck_plant import PUCK_DEFAULTS
except ImportError:
    from tools.sim_toolkit.plant.puck_plant import PUCK_DEFAULTS

DT = 0.1


def SetPressure(bar):
    return {"op": "set", "mode": "P", "target": bar}


def SetFlowRate(mls):
    return {"op": "set", "mode": "Q", "target": mls}


def PumpOff():
    return {"op": "off"}


def RampPressure(target, rate):
    return {"op": "ramp", "target": target, "rate": rate}


def WaitUntil(sec):
    return {"op": "wait", "t": sec}


def Conditional(fn):
    return {"op": "cond", "fn": fn}


def EndBrew():
    return {"op": "end"}


BREW_PRESSURE = 10.0

PROFILES = {
    "Londinium": [
        SetFlowRate(3.0), WaitUntil(5.0), RampPressure(9.0, 1.0),
        WaitUntil(20.0), SetPressure(6.0),
    ],
    "Bloom": [
        SetPressure(6.0), WaitUntil(5.0), PumpOff(), WaitUntil(15.0),
        SetPressure(BREW_PRESSURE),
    ],
    "Declining": [
        SetPressure(BREW_PRESSURE), WaitUntil(5.0),
        RampPressure(1.0, -0.27),
    ],
    "Slayer": [
        Conditional(lambda P, Q: P < 2.0),
        SetFlowRate(2.0),
        Conditional(lambda P, Q: P >= 3.0),
        RampPressure(9.0, 1.0),
        WaitUntil(10.0),
        RampPressure(6.0, -1.0),
    ],
    "Allonge": [
        SetPressure(3.0), WaitUntil(3.0), SetFlowRate(4.5),
        WaitUntil(40.0), EndBrew(),
    ],
}


def make_puck(rng, G0):
    puck = dict(PUCK_DEFAULTS)
    puck.update({
        "G0": G0,
        "beta": rng.uniform(*PUCK_DEFAULTS["beta_range"]),
        "C_air_scale": rng.uniform(*PUCK_DEFAULTS["C_air_scale_range"]),
        "n": 1.0,
        "compaction_rate": PUCK_DEFAULTS["compaction_rate_per_s"] * rng.uniform(0.5, 1.5),
        "erosion_rate": PUCK_DEFAULTS["erosion_rate_per_s"] * rng.uniform(0.5, 1.5),
        "tau_wet": PUCK_DEFAULTS["tau_wet_s"] * rng.uniform(0.6, 1.4),
        "wet_start": PUCK_DEFAULTS["wet_start_frac"],
    })
    return puck
