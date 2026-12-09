from __future__ import annotations

import html
import json
import math
import statistics
import subprocess
import sys
from pathlib import Path
from typing import Any


SIM_DIR = Path(__file__).resolve().parent
REPO_ROOT = SIM_DIR.parents[1]

from .campaigns import cascade_campaign as cascade_campaign_module
from .profiles import cascade_profiles as cascade_profiles_module
from .analysis import greybox_fit as greybox_fit_module
from .campaigns import mc_cascade as mc_cascade_module


def inventory() -> dict[str, Any]:
    return {
        "controller": "CascadeController",
        "twin": "cascade_controller_ref.py",
        "firmware_mirror": "src/CascadeController.h",
        "plant": "puck_plant.py",
        "pump": "PumpModel",
        "profiles": list(cascade_profiles_module.PROFILES),
        "profile_g0_ranges": cascade_profiles_module.PROFILE_G0,
        "supported_commands": [
            "inventory",
            "selftest",
            "test",
            "step",
            "profile",
            "profiles",
            "campaign",
            "fit",
            "report",
        ],
    }


def run_selftest() -> dict[str, Any]:
    script = SIM_DIR / "controller" / "cascade_controller_ref.py"
    result = subprocess.run(
        [sys.executable, str(script)],
        cwd=SIM_DIR,
        capture_output=True,
        text=True,
    )
    return {
        "status": "passed" if result.returncode == 0 else "failed",
        "exit_code": result.returncode,
        "stdout": result.stdout,
        "stderr": result.stderr,
    }


def run_regression(all_tests: bool = False) -> dict[str, Any]:
    if all_tests:
        args = [
            sys.executable,
            "-m",
            "unittest",
            "discover",
            "-s",
            str(SIM_DIR / "tests"),
            "-p",
            "test_*.py",
            "-t",
            str(REPO_ROOT),
            "-v",
        ]
    else:
        args = [
            sys.executable,
            "-m",
            "unittest",
            "tools.sim_toolkit.tests.test_sim_model",
            "-v",
        ]
    result = subprocess.run(
        args,
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
    )
    return {
        "status": "passed" if result.returncode == 0 else "failed",
        "exit_code": result.returncode,
        "suite": "all" if all_tests else "cascade-regression",
        "stdout": result.stdout,
        "stderr": result.stderr,
    }


def run_step(
    *,
    authority: float = 0.62,
    g0: float = 0.22,
    seed: int = 900,
    dead: float = 0.065,
    noise: float = 1.0,
    auth_err: float = 1.0,
) -> dict[str, Any]:
    result = cascade_campaign_module.run_case(
        authority,
        g0,
        seed,
        dead=dead,
        noise=noise,
        auth_err=auth_err,
    )
    return {
        "controller": "CascadeController",
        "scenario": "step-3-to-8-bar",
        "parameters": {
            "authority": authority,
            "G0": g0,
            "seed": seed,
            "dead_time_s": dead,
            "noise_scale": noise,
            "pump_authority_error": auth_err,
        },
        **result,
    }


def _profile_metrics(name: str, stages: list[dict[str, Any]], log: list[tuple] | None,
                     switch_bumps: list[float]) -> dict[str, Any]:
    if log is None:
        return {
            "profile": name,
            "diverged": True,
            "peak_bar": None,
            "final_pressure_bar": None,
            "max_duty": None,
            "mean_duty": None,
            "settled_rms_bar": None,
            "max_pressure_flow_switch_bump": max(switch_bumps) if switch_bumps else 0.0,
        }

    pressure_errors: list[float] = []
    for i in range(15, len(log)):
        row = log[i]
        target = row[1]
        mode = row[3]
        if mode != "P" or not target or target <= 0.3:
            continue
        if all(
            log[i - m][3] == "P" and log[i - m][1] == target
            for m in range(1, 12)
        ) and all(
            abs(log[i - m][2] - target) < 1.5
            for m in range(0, 5)
        ):
            pressure_errors.append(row[2] - target)

    pressures = [row[2] for row in log]
    duties = [row[4] for row in log]
    return {
        "profile": name,
        "diverged": False,
        "peak_bar": round(max(pressures), 3),
        "final_pressure_bar": round(pressures[-1], 3),
        "max_duty": round(max(duties), 3),
        "mean_duty": round(statistics.fmean(duties), 3),
        "settled_rms_bar": round(
            math.sqrt(sum(e * e for e in pressure_errors) / len(pressure_errors)),
            3,
        ) if pressure_errors else None,
        "max_pressure_flow_switch_bump": round(max(switch_bumps), 3) if switch_bumps else 0.0,
    }


def run_named_profile(
    name: str,
    *,
    g0: float | None = None,
    authority: float = 0.70,
    seed: int = 200,
    air_fill_ml: float = 8.0,
    max_t: float = 45.0,
) -> dict[str, Any]:
    if name not in cascade_profiles_module.PROFILES:
        raise KeyError(
            f"Unknown profile {name!r}; choose from {list(cascade_profiles_module.PROFILES)}"
        )
    stages = cascade_profiles_module.PROFILES[name]
    if g0 is None:
        lo, hi = cascade_profiles_module.PROFILE_G0[name]
        g0 = math.sqrt(lo * hi)
    result = cascade_profiles_module.run_profile(
        stages,
        g0,
        seed=seed,
        air_fill_ml=air_fill_ml,
        authority=authority,
        max_t=max_t,
    )
    if result is None:
        log = None
        switch_bumps: list[float] = []
    else:
        log, switch_bumps = result
    metrics = _profile_metrics(name, stages, log, switch_bumps)
    metrics["parameters"] = {
        "G0": g0,
        "authority": authority,
        "seed": seed,
        "air_fill_ml": air_fill_ml,
        "max_t": max_t,
    }
    return metrics


def run_profile_campaign(n: int = 12) -> dict[str, Any]:
    return {
        "controller": "CascadeController",
        "n_per_profile": n,
        "profiles": cascade_profiles_module.campaign(n=n),
    }


def run_widened_campaign(n: int = 500) -> dict[str, Any]:
    return {
        "controller": "CascadeController",
        "campaign": mc_cascade_module.campaign(N=n),
    }


def run_greybox_fit(train_name: str = "train",
                    val_name: str = "heldout",
                    seed: int = 1) -> dict[str, Any]:
    _, duty_train, pressure_train = greybox_fit_module.load_shot(train_name)
    _, duty_val, pressure_val = greybox_fit_module.load_shot(val_name)

    train_params, train_rms = greybox_fit_module.fit(
        duty_train, pressure_train, seed=seed
    )
    val_params, val_rms = greybox_fit_module.fit(
        duty_val, pressure_val, seed=seed
    )

    best_cost = float("inf")
    transfer_params: dict[str, Any] | None = None
    for g0 in (0.12, 0.18, 0.25, 0.32, 0.42, 0.55):
        for air_fill in (2.0, 8.0, 20.0, 40.0):
            cost = greybox_fit_module.replay_rms(
                duty_val,
                pressure_val,
                authority=train_params["authority"],
                G0=g0,
                air_fill=air_fill,
                seed=seed,
            )
            if cost < best_cost:
                best_cost = cost
                transfer_params = {
                    "authority": train_params["authority"],
                    "G0": g0,
                    "air_fill_ml": air_fill,
                }

    return {
        "train": train_name,
        "val": val_name,
        "train_params": train_params,
        "train_rms_bar": round(train_rms, 3),
        "val_params": val_params,
        "val_own_rms_bar": round(val_rms, 3),
        "transfer_params": transfer_params,
        "transfer_rms_bar": round(best_cost, 3),
    }


def _row_table(headers: list[str], rows: list[list[Any]]) -> str:
    head = "".join(f"<th>{html.escape(str(v))}</th>" for v in headers)
    body = "".join(
        "<tr>" + "".join(f"<td>{html.escape(str(v))}</td>" for v in row) + "</tr>"
        for row in rows
    )
    return f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>"


def build_report(
    output_json: Path,
    output_html: Path,
    *,
    campaign_n: int = 500,
    profile_n: int = 12,
) -> dict[str, Any]:
    selftest = run_selftest()
    campaign = run_widened_campaign(campaign_n)
    profiles = run_profile_campaign(profile_n)
    report = {
        "deterministic": True,
        "controller": "CascadeController",
        "selftest": selftest,
        "widened_campaign": campaign,
        "profile_campaign": profiles,
        "sources": {
            "twin": "sim/cascade_controller_ref.py",
            "firmware": "src/CascadeController.h",
            "plant": "sim/puck_plant.py",
            "regression": "sim/test_sim_model.py",
        },
    }

    output_json.parent.mkdir(parents=True, exist_ok=True)
    output_html.parent.mkdir(parents=True, exist_ok=True)
    output_json.write_text(json.dumps(report, indent=2), encoding="utf-8")

    profile_rows = [
        [
            name,
            result.get("peak"),
            result.get("settled_rms"),
            result.get("diverged"),
        ]
        for name, result in profiles["profiles"].items()
    ]
    mc = campaign["campaign"]
    html_report = f"""<!doctype html>
<html><head><meta charset="utf-8"><title>Lupa CascadeController report</title>
<style>
body{{font-family:system-ui,sans-serif;margin:2rem;max-width:1000px}}
table{{border-collapse:collapse;width:100%;margin:1rem 0}}
th,td{{border:1px solid #ccc;padding:.45rem;text-align:left}}
th{{background:#eee}}
.pass{{color:#167d32}} .fail{{color:#b42318}}
</style></head><body>
<h1>Lupa CascadeController simulation report</h1>
<h2>Self-test</h2>
<p class="{html.escape("pass" if selftest["status"] == "passed" else "fail")}">
{html.escape(selftest["status"])}</p>
<h2>Widened Monte Carlo</h2>
<pre>{html.escape(json.dumps(mc, indent=2))}</pre>
<h2>Named profiles</h2>
{_row_table(["Profile", "Peak bar", "Settled RMS bar", "Diverged"], profile_rows)}
</body></html>"""
    output_html.write_text(html_report, encoding="utf-8")
    report["artifacts"] = {
        "json": str(output_json.resolve()),
        "html": str(output_html.resolve()),
    }
    output_json.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report
