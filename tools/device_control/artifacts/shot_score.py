"""shot_score.py -- score a decoded shot snapshot (supervisor-shot-scorer).

Turns a shot snapshot (from shot.decode_snapshot) into a compact, objective quality report: settled
pressure regulation, preinfusion charge time, peak/OPV headroom, net volume, and -- for v4 snapshots --
the abnormal-condition summary (no-puck / blocked / channeling). Produces per-metric values plus a
verdict so shots can be compared while tuning. Pure analysis; no device interaction.
"""
from __future__ import annotations
import math
from typing import Any

OPV_BAR = 11.0
CONDITION_NAMES = {0: "normal", 1: "no_puck", 2: "blocked", 3: "channeling"}


def score(snapshot: dict[str, Any]) -> dict[str, Any]:
    meta = snapshot["meta"]
    s = snapshot["samples"]
    if not s:
        return {"verdict": "empty", "reason": "no samples"}

    def col(name):
        return [row.get(name) for row in s] if name in s[0] else None

    t = [row["t_s"] for row in s]
    cmd = col("command_bar"); P = col("pressure_bar")
    duty = col("duty"); flow1 = col("flow1_ml_s")
    cond = col("condition_code")

    # --- settled regulation: command flat >=1.2 s AND arrived (|P-cmd|<1.5 for last 0.5 s), cmd>3.5 ---
    n = len(s)
    win = max(1, int(round(1.2 / max((t[1] - t[0]) if n > 1 else 0.1, 1e-3))))
    err = []
    for i in range(win, n):
        c = cmd[i]
        if c is None or c <= 3.5:
            continue
        flat = all(abs(cmd[i - m] - c) < 1e-6 for m in range(1, win))
        arrived = all(abs(P[i - m] - c) < 1.5 for m in range(0, min(5, i + 1)))
        if flat and arrived:
            err.append(P[i] - c)
    settled_rms = math.sqrt(sum(e * e for e in err) / len(err)) if err else None
    settled_offset = (sum(err) / len(err)) if err else None

    # --- preinfusion / charge time: time to first reach 80% of the brew target ---
    target = meta.get("brew_target_bar") or (max(cmd) if cmd else 0.0)
    t_charge = None
    if target and target > 1.0:
        thr = 0.8 * target
        for i in range(n):
            if P[i] >= thr:
                t_charge = round(t[i], 2); break

    peak = max(P)
    # --- abnormal-condition summary (v4) ---
    cond_summary = None; channeling_frac = None
    if cond is not None:
        from collections import Counter
        c = Counter(int(round(x)) for x in cond)
        tot = sum(c.values())
        cond_summary = {CONDITION_NAMES.get(k, k): round(v / tot, 3) for k, v in c.items() if k != 0}
        channeling_frac = round(c.get(3, 0) / tot, 3)

    # --- verdict: severe conditions -> poor; a lone minor issue -> warn ---
    severe = []; minor = []
    if peak > OPV_BAR + 0.3:
        severe.append(f"peak {peak:.1f} bar over OPV")
    if settled_rms is not None and settled_rms > 1.0:
        severe.append(f"unstable regulation ({settled_rms:.2f} bar RMS)")
    elif settled_rms is not None and settled_rms > 0.6:
        minor.append(f"loose regulation ({settled_rms:.2f} bar RMS)")
    if cond_summary and cond_summary.get("no_puck", 0) > 0.3:
        severe.append("no-puck detected")
    if cond_summary and cond_summary.get("blocked", 0) > 0.3:
        severe.append("blocked/too-tight")
    if channeling_frac and channeling_frac > 0.15:
        severe.append(f"channeling {channeling_frac*100:.0f}% of hold")
    if meta.get("abort_reason") not in (None, "none", "lever_release"):
        severe.append(f"abort: {meta.get('abort_reason')}")
    reasons = severe + minor
    verdict = "poor" if severe else ("warn" if minor else "good")

    return {
        "verdict": verdict,
        "reasons": reasons,
        "settled_rms_bar": round(settled_rms, 3) if settled_rms is not None else None,
        "settled_offset_bar": round(settled_offset, 3) if settled_offset is not None else None,
        "peak_bar": round(peak, 2),
        "opv_headroom_bar": round(OPV_BAR - peak, 2),
        "charge_time_s": t_charge,
        "duration_s": meta.get("duration_s"),
        "net_volume_ml": meta.get("final_volume_ml"),
        "brew_target_bar": target,
        "condition_summary": cond_summary,
        "channeling_frac": channeling_frac,
    }


def load_snapshot(path: str) -> dict[str, Any]:
    """Load a decoded shot snapshot from a pulled snapshot.json, a shot directory, or a raw .bin."""
    import json, os
    if os.path.isdir(path):
        # a shot dir, or a shot-pull output dir containing shot_NNNNNN/
        cand = os.path.join(path, "snapshot.json")
        if not os.path.exists(cand):
            subs = [d for d in sorted(os.listdir(path)) if d.startswith("shot_")]
            if subs:
                cand = os.path.join(path, subs[0], "snapshot.json")
        path = cand
    if path.endswith(".json"):
        return json.load(open(path))
    # raw wire snapshot
    from ..api.shot import decode_snapshot
    return decode_snapshot(open(path, "rb").read())


if __name__ == "__main__":
    import sys, json
    if "--selftest" in sys.argv:
        import os
        here = os.path.dirname(__file__)
        shot = os.path.join(here, "..", "..", "sim", "lupa-shots",
                            "shot_cascade_20260909", "shot_000001", "snapshot.json")
        r = score(load_snapshot(os.path.abspath(shot)))
        assert r["verdict"] in ("good", "warn", "poor"), r
        assert "settled_rms_bar" in r, r
        print("shot_score selftest PASS:", {k: r[k] for k in ("verdict", "settled_rms_bar",
              "settled_within_0p5_frac", "peak_bar") if k in r})
        sys.exit(0)
    print(json.dumps(score(load_snapshot(sys.argv[1])), indent=2))
