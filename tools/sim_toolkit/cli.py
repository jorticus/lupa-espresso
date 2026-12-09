from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from .core import (
    build_report,
    inventory,
    run_named_profile,
    run_profile_campaign,
    run_step,
    run_widened_campaign,
    run_greybox_fit,
    run_regression,
    run_selftest,
)


def _add_json(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--json", action="store_true", help="Print one JSON object")


def _print_result(result: dict[str, Any], as_json: bool) -> None:
    if as_json:
        print(json.dumps(result, separators=(",", ":"), sort_keys=True))
    else:
        print(json.dumps(result, indent=2, sort_keys=True))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m tools.sim_toolkit",
        description="Clean toolkit for the shipped Lupa CascadeController and its simulation plant",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    inventory_cmd = sub.add_parser("inventory", help="Show the supported model surface")
    _add_json(inventory_cmd)

    selftest_cmd = sub.add_parser("selftest", help="Run the cascade twin self-test")
    _add_json(selftest_cmd)

    test_cmd = sub.add_parser("test", help="Run simulation regression suites")
    test_cmd.add_argument("--all", action="store_true", help="Run every sim/test_*.py module")
    test_cmd.add_argument("--stream", action="store_true", help="Stream unittest output")
    _add_json(test_cmd)

    step_cmd = sub.add_parser("step", help="Run a fixed step-to-8-bar cascade scenario")
    step_cmd.add_argument("--authority", type=float, default=0.62)
    step_cmd.add_argument("--g0", type=float, default=0.22)
    step_cmd.add_argument("--seed", type=int, default=900)
    step_cmd.add_argument("--dead", type=float, default=0.065)
    step_cmd.add_argument("--noise", type=float, default=1.0)
    step_cmd.add_argument("--auth-err", type=float, default=1.0)
    _add_json(step_cmd)

    profile_cmd = sub.add_parser("profile", help="Run one firmware-named profile")
    profile_cmd.add_argument("name")
    profile_cmd.add_argument("--g0", type=float)
    profile_cmd.add_argument("--authority", type=float, default=0.70)
    profile_cmd.add_argument("--seed", type=int, default=200)
    profile_cmd.add_argument("--air-fill", type=float, default=8.0)
    profile_cmd.add_argument("--max-t", type=float, default=45.0)
    _add_json(profile_cmd)

    profiles_cmd = sub.add_parser("profiles", help="Run all five named profiles")
    profiles_cmd.add_argument("--n", type=int, default=12)
    _add_json(profiles_cmd)

    campaign_cmd = sub.add_parser("campaign", help="Run the widened-prior Monte-Carlo campaign")
    campaign_cmd.add_argument("--n", type=int, default=500)
    _add_json(campaign_cmd)

    fit_cmd = sub.add_parser("fit", help="Fit and transfer a plant against recorded shots")
    fit_cmd.add_argument("--train", default="train")
    fit_cmd.add_argument("--val", default="heldout")
    fit_cmd.add_argument("--seed", type=int, default=1)
    _add_json(fit_cmd)

    report_cmd = sub.add_parser("report", help="Generate JSON and HTML cascade reports")
    package_dir = Path(__file__).resolve().parent
    report_cmd.add_argument("--json-output", type=Path,
                            default=package_dir / "reports" / "cascade_report.json")
    report_cmd.add_argument("--html-output", type=Path,
                            default=package_dir / "reports" / "cascade_report.html")
    report_cmd.add_argument("--campaign-n", type=int, default=500)
    report_cmd.add_argument("--profile-n", type=int, default=12)
    report_cmd.add_argument("--json", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "inventory":
            result = inventory()
            _print_result(result, args.json)
            return 0
        if args.command == "selftest":
            result = run_selftest()
            _print_result(result, args.json)
            return 0 if result["status"] == "passed" else 1
        if args.command == "test":
            result = run_regression(all_tests=args.all)
            if args.stream:
                sys.stdout.write(result["stdout"])
                sys.stderr.write(result["stderr"])
            elif args.json:
                _print_result({
                    "status": result["status"],
                    "exit_code": result["exit_code"],
                    "suite": result["suite"],
                }, True)
            else:
                sys.stdout.write(result["stdout"])
                sys.stderr.write(result["stderr"])
            return result["exit_code"]
        if args.command == "step":
            result = run_step(
                authority=args.authority,
                g0=args.g0,
                seed=args.seed,
                dead=args.dead,
                noise=args.noise,
                auth_err=args.auth_err,
            )
            _print_result(result, args.json)
            return 0
        if args.command == "profile":
            result = run_named_profile(
                args.name,
                g0=args.g0,
                authority=args.authority,
                seed=args.seed,
                air_fill_ml=args.air_fill,
                max_t=args.max_t,
            )
            _print_result(result, args.json)
            return 0
        if args.command == "profiles":
            result = run_profile_campaign(n=args.n)
            _print_result(result, args.json)
            return 0
        if args.command == "campaign":
            result = run_widened_campaign(n=args.n)
            _print_result(result, args.json)
            return 0
        if args.command == "fit":
            result = run_greybox_fit(args.train, args.val, seed=args.seed)
            _print_result(result, args.json)
            return 0
        if args.command == "report":
            result = build_report(
                args.json_output,
                args.html_output,
                campaign_n=args.campaign_n,
                profile_n=args.profile_n,
            )
            _print_result(result, args.json)
            return 0
    except (KeyError, ValueError, FileNotFoundError) as exc:
        result = {"status": "error", "message": str(exc)}
        _print_result(result, True)
        return 2
    return 2
