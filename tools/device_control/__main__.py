"""Noninteractive command-line entry point for Phase 1 Lupa capture."""

from __future__ import annotations

import argparse
import asyncio
import json
from pathlib import Path
import sys
from typing import Any

from .api.capture import run_passive_capture
from .api.client import ApiClient, CommandRejected, ConnectionFailure
from .api.shot import pull_shot, shot_status
from .api.protocol import ProtocolError

EXIT_SUCCESS = 0
EXIT_REJECTED = 2
EXIT_LOCAL_TIMEOUT = 3
EXIT_CONNECTION = 4
EXIT_INTEGRITY = 5
EXIT_FIRMWARE = 6


def _add_host_argument(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--host", required=True, help="Lupa hostname or IP address")
    parser.add_argument(
        "--json",
        action="store_true",
        help="Accepted for compatibility; normal output is always one JSON object",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m tools.device_control",
        description="Read-only Lupa status and bounded passive telemetry capture",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    for name in ("capabilities", "status"):
        command = subparsers.add_parser(name)
        _add_host_argument(command)

    capture = subparsers.add_parser("capture")
    _add_host_argument(capture)
    capture.add_argument("--duration", type=float, required=True, help="Seconds")
    capture.add_argument(
        "--output",
        type=Path,
        default=Path.home() / "Documents" / "LupaCaptures",
    )

    capture_status = subparsers.add_parser("capture-status")
    _add_host_argument(capture_status)
    capture_status.add_argument("--run-id")

    stop = subparsers.add_parser("stop")
    _add_host_argument(stop)
    stop.add_argument("--run-id", required=True)
    stop.add_argument("--reason", default="operator_request")

    shot_status_cmd = subparsers.add_parser("shot-status")
    _add_host_argument(shot_status_cmd)

    shot_pull = subparsers.add_parser("shot-pull")
    _add_host_argument(shot_pull)
    shot_pull.add_argument(
        "--output",
        type=Path,
        default=Path.home() / "Documents" / "LupaShots",
    )
    shot_pull.add_argument(
        "--description", default=None,
        help="Operator outcome/taste note to store with the shot snapshot",
    )

    return parser


async def _execute(arguments: argparse.Namespace) -> dict[str, Any]:
    if arguments.command == "capture":
        return await run_passive_capture(
            arguments.host,
            arguments.duration,
            arguments.output,
        )

    if arguments.command == "shot-status":
        result = await shot_status(arguments.host)
        return {"status": "success", "code": "ok", "result": result}
    if arguments.command == "shot-pull":
        return await pull_shot(
            arguments.host, arguments.output, description=arguments.description
        )
    async with ApiClient(arguments.host) as client:
        if arguments.command == "capabilities":
            return await client.command("capabilities.get")
        if arguments.command == "status":
            return await client.command("status.get")
        if arguments.command == "capture-status":
            response = await client.command("capture.status")
            if arguments.run_id:
                observed = response.get("result", {}).get("capture", {}).get("run_id")
                response["run_id_matches"] = observed == arguments.run_id
            return response
        if arguments.command == "stop":
            return await client.command(
                "capture.stop",
                {"run_id": arguments.run_id, "reason": arguments.reason},
            )
    raise ValueError(f"unsupported command {arguments.command}")


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    arguments = parser.parse_args(argv)
    exit_code = EXIT_SUCCESS
    result: dict[str, Any]
    try:
        result = asyncio.run(_execute(arguments))
        if result.get("quality_verdict") == "failed":
            exit_code = EXIT_INTEGRITY
    except CommandRejected as error:
        result = {
            "status": "rejected",
            "code": error.response.get("code", "rejected"),
            "message": error.response.get("message", ""),
            "response": error.response,
        }
        exit_code = EXIT_REJECTED
    except ProtocolError as error:
        result = {
            "status": "error",
            "code": "integrity_failure",
            "message": str(error),
        }
        exit_code = EXIT_INTEGRITY
    except (ConnectionFailure, OSError) as error:
        result = {
            "status": "error",
            "code": "connection_failure",
            "message": str(error),
        }
        exit_code = EXIT_CONNECTION
    except (ValueError, KeyError, json.JSONDecodeError) as error:
        result = {
            "status": "error",
            "code": "invalid_result",
            "message": str(error),
        }
        exit_code = EXIT_INTEGRITY
    except KeyboardInterrupt:
        result = {
            "status": "cancelled",
            "code": "local_cancelled",
            "message": "local process cancelled; firmware state was not mutated",
        }
        exit_code = EXIT_LOCAL_TIMEOUT
    except Exception as error:
        result = {
            "status": "error",
            "code": "internal_error",
            "message": str(error),
        }
        exit_code = EXIT_CONNECTION

    print(json.dumps(result, separators=(",", ":"), sort_keys=True))
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
