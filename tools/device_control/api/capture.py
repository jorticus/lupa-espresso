"""Bounded passive-capture orchestration and reconnect reconciliation."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
import statistics
import sys
import time
from typing import Any

from .client import ApiClient, ConnectionFailure, reconcile_capture, websocket_url
from .protocol import (
    BootChangedError,
    DecodedFrame,
    ProtocolError,
    SequenceGap,
    SequenceTracker,
    decode_frame,
)
from ..artifacts.storage import ArtifactWriter


def _progress(message: str) -> None:
    print(message, file=sys.stderr, flush=True)


def _percentile(values: list[int], percentile: float) -> int | None:
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, int((len(ordered) - 1) * percentile))
    return ordered[index]


async def _connect_capture(host: str) -> Any:
    try:
        import websockets

        return await websockets.connect(
            websocket_url(host, "/api/v1/capture"),
            open_timeout=5,
            close_timeout=2,
            ping_interval=20,
            max_size=4096,
        )
    except Exception as error:
        raise ConnectionFailure(str(error)) from error


class PassiveCapture:
    def __init__(
        self,
        host: str,
        duration_seconds: float,
        output_root: Path,
    ) -> None:
        self.host = host
        self.duration_seconds = duration_seconds
        self.output_root = output_root
        self.writer: ArtifactWriter | None = None
        self.command_log: list[dict[str, Any]] = []
        self.frame_count = 0
        self.first_frame: dict[str, Any] | None = None
        self.last_frame: dict[str, Any] | None = None
        self.acquisition_intervals: list[int] = []
        self.arrival_intervals_ms: list[int] = []
        self.gaps: list[SequenceGap] = []
        self.subscription_gaps: list[dict[str, Any]] = []
        self.integrity_errors: list[str] = []
        self.last_arrival_monotonic_ns: int | None = None

    def _log_command(self, entry: dict[str, Any]) -> None:
        if self.writer is None:
            self.command_log.append(entry)
        elif entry.get("direction") == "event":
            self.writer.log_event(entry)
        else:
            self.writer.log_command(entry)

    async def run(self) -> dict[str, Any]:
        maximum_duration_ms = int(self.duration_seconds * 1000)
        if maximum_duration_ms < 1000:
            raise ValueError("capture duration must be at least one second")

        _progress(f"Connecting to {self.host}")
        async with ApiClient(self.host, logger=self._log_command) as control:
            capabilities = await control.command("capabilities.get")
            initial_status = await control.command("status.get")
            clock_samples = await control.clock_ping()
            _progress("Starting firmware-bounded passive capture")
            start = await control.command(
                "capture.start",
                {
                    "maximum_duration_ms": maximum_duration_ms,
                    "channels": "all",
                    "nominal_rate_hz": 10,
                },
            )
            boot_id = start["boot_id"]
            run_id = start["result"]["run_id"]
            run_id_int = int(run_id, 16)
            boot_id_int = int(boot_id, 16)

            self.writer = ArtifactWriter(
                self.output_root,
                run_id,
                {
                    "host": self.host,
                    "requested_duration_seconds": self.duration_seconds,
                    "capabilities": capabilities,
                    "initial_status": initial_status,
                    "capture_start": start,
                    "clock_sync": clock_samples,
                },
            )
            for entry in self.command_log:
                self._log_command(entry)
            self.command_log.clear()

            tracker = SequenceTracker(
                expected_boot_id=boot_id_int,
                expected_run_id=run_id_int,
            )
            stop_sent = False
            reconnect_started: float | None = None
            next_sequence = int(start["result"]["start_sequence"])
            completed = False

            while not completed:
                telemetry = None
                try:
                    telemetry = await _connect_capture(self.host)
                    await telemetry.send(
                        json.dumps(
                            {
                                "api_version": 1,
                                "command": "capture.subscribe",
                                "run_id": run_id,
                                "from_sequence": next_sequence,
                            },
                            separators=(",", ":"),
                            sort_keys=True,
                        )
                    )
                    acknowledgement = json.loads(
                        await asyncio.wait_for(telemetry.recv(), timeout=2)
                    )
                    if not acknowledgement.get("accepted", False):
                        raise ConnectionFailure(
                            f"telemetry subscribe rejected: "
                            f"{acknowledgement.get('code')}"
                        )
                    if acknowledgement.get("boot_id") != boot_id:
                        raise BootChangedError("boot changed during subscription")
                    if not acknowledgement.get("resume_available", False):
                        gap = {
                            "requested_sequence": next_sequence,
                            "oldest_available_sequence": acknowledgement.get(
                                "oldest_available_sequence"
                            ),
                        }
                        self.subscription_gaps.append(gap)
                        self.writer.log_event(
                            {"event": "telemetry.resume_unavailable", **gap}
                        )

                    reconnect_started = None
                    while True:
                        deadline_seconds = (
                            int(start["result"]["stop_deadline_us"]) / 1e6
                        )
                        # Host duration is observational; firmware deadline remains authoritative.
                        if (
                            not stop_sent
                            and self.last_frame
                            and int(self.last_frame["sampler_timestamp_us"]) / 1e6
                            >= deadline_seconds - 0.15
                        ):
                            await control.command(
                                "capture.stop",
                                {"run_id": run_id, "reason": "host_duration_elapsed"},
                            )
                            stop_sent = True

                        try:
                            message = await asyncio.wait_for(
                                telemetry.recv(),
                                timeout=2,
                            )
                        except asyncio.TimeoutError:
                            raise ConnectionFailure(
                                "telemetry was stale for two seconds"
                            ) from None

                        if isinstance(message, str):
                            self.writer.log_event(
                                {
                                    "event": "telemetry.text",
                                    "host_monotonic_ns": time.perf_counter_ns(),
                                    "payload": json.loads(message),
                                }
                            )
                            continue

                        raw_frame = bytes(message)
                        received_monotonic_ns = time.perf_counter_ns()
                        received_utc_ns = time.time_ns()
                        try:
                            frame = decode_frame(raw_frame)
                        except ProtocolError as error:
                            self.integrity_errors.append(str(error))
                            self.writer.write_invalid_frame(
                                raw_frame,
                                host_monotonic_ns=received_monotonic_ns,
                                host_utc_ns=received_utc_ns,
                            )
                            raise
                        for gap in tracker.observe(frame):
                            self.gaps.append(gap)
                        self.writer.write_frame(
                            frame,
                            host_monotonic_ns=received_monotonic_ns,
                            host_utc_ns=received_utc_ns,
                        )
                        values = frame.values
                        if self.first_frame is None:
                            self.first_frame = dict(values)
                        self.last_frame = dict(values)
                        self.frame_count += 1
                        acquisition_dt = int(values["acquisition_dt_us"])
                        if acquisition_dt > 0:
                            self.acquisition_intervals.append(acquisition_dt)
                        if self.last_arrival_monotonic_ns is not None:
                            arrival_ms = int(
                                (received_monotonic_ns - self.last_arrival_monotonic_ns)
                                / 1_000_000
                            )
                            self.arrival_intervals_ms.append(arrival_ms)
                        self.last_arrival_monotonic_ns = received_monotonic_ns
                        next_sequence = frame.capture_sequence + 1

                        if frame.values["flags"] & (1 << 18):
                            completed = True
                            break
                except (ConnectionFailure, OSError) as error:
                    if reconnect_started is None:
                        reconnect_started = time.monotonic()
                    status = await control.command("status.get")
                    reconciliation = reconcile_capture(boot_id, run_id, status)
                    self.writer.log_event(
                        {
                            "event": "telemetry.disconnected",
                            "error": str(error),
                            "reconciliation": reconciliation,
                            "status": status,
                        }
                    )
                    if reconciliation == "rebooted":
                        raise BootChangedError(
                            "firmware rebooted during passive capture"
                        ) from error
                    if reconciliation == "completed":
                        completed = True
                    elif (
                        reconciliation != "active"
                        or time.monotonic() - reconnect_started > 10
                    ):
                        raise ConnectionFailure(
                            "capture could not be reconciled after disconnect"
                        ) from error
                    else:
                        await asyncio.sleep(0.5)
                finally:
                    if telemetry is not None:
                        await telemetry.close()

            final_status = await control.command("status.get")
            return self._finalize(
                boot_id=boot_id,
                run_id=run_id,
                start=start,
                final_status=final_status,
            )

    def _finalize(
        self,
        *,
        boot_id: str,
        run_id: str,
        start: dict[str, Any],
        final_status: dict[str, Any],
    ) -> dict[str, Any]:
        assert self.writer is not None
        intervals = self.acquisition_intervals
        telemetry_gap_count = sum(
            gap.missing for gap in self.gaps if gap.kind == "telemetry"
        )
        acquisition_gap_count = sum(
            gap.missing for gap in self.gaps if gap.kind == "acquisition"
        )
        first = self.first_frame or {}
        last = self.last_frame or {}
        final_counters = final_status.get("result", {}).get("counters", {})
        final_producer_overrun = int(
            final_counters.get(
                "telemetry_overrun",
                last.get("capture_overrun_total", 0),
            )
        )
        final_network_drop = int(
            final_counters.get("network_drop", last.get("network_drop_total", 0))
        )
        producer_overrun_delta = final_producer_overrun - int(
            first.get("capture_overrun_total", 0)
        )
        network_drop_delta = final_network_drop - int(
            first.get("network_drop_total", 0)
        )
        unexplained_gaps = max(0, telemetry_gap_count - network_drop_delta)
        arrival_intervals_ms = self.arrival_intervals_ms
        expected_samples = int(round(self.duration_seconds * 10))
        sample_tolerance = max(2, int(expected_samples * 0.02))

        quality = {
            "verdict": "passed",
            "sample_count": self.frame_count,
            "acquisition_dt_us": {
                "minimum": min(intervals) if intervals else None,
                "maximum": max(intervals) if intervals else None,
                "median": int(statistics.median(intervals)) if intervals else None,
                "p99": _percentile(intervals, 0.99),
                "over_250ms": sum(value > 250000 for value in intervals),
            },
            "network_arrival_dt_ms": {
                "minimum": (
                    min(arrival_intervals_ms) if arrival_intervals_ms else None
                ),
                "maximum": (
                    max(arrival_intervals_ms) if arrival_intervals_ms else None
                ),
                "p99": _percentile(arrival_intervals_ms, 0.99),
            },
            "expected_sample_count": expected_samples,
            "sample_count_tolerance": sample_tolerance,
            "sequence": {
                "acquisition_missing": acquisition_gap_count,
                "telemetry_missing": telemetry_gap_count,
                "unexplained_missing": unexplained_gaps,
                "subscription_gaps": self.subscription_gaps,
            },
            "counters": {
                "producer_overrun_delta": producer_overrun_delta,
                "network_drop_delta": network_drop_delta,
            },
            "integrity_errors": self.integrity_errors,
        }
        failure_reasons: list[str] = []
        if self.frame_count == 0:
            failure_reasons.append("no_telemetry")
        elif abs(self.frame_count - expected_samples) > sample_tolerance:
            failure_reasons.append("sample_count")
        if self.frame_count and not (int(last.get("flags", 0)) & (1 << 18)):
            failure_reasons.append("missing_final_frame")
        if producer_overrun_delta != 0:
            failure_reasons.append("producer_overrun")
        if unexplained_gaps != 0:
            failure_reasons.append("unexplained_sequence_gap")
        if intervals and (
            _percentile(intervals, 0.99) not in range(80000, 120001)
            or max(intervals) > 250000
        ):
            failure_reasons.append("acquisition_timing")
        if self.integrity_errors:
            failure_reasons.append("integrity_error")
        if failure_reasons:
            quality["verdict"] = "failed"
        quality["failure_reasons"] = failure_reasons

        summary = {
            "status": "success" if quality["verdict"] == "passed" else "failed",
            "code": (
                "capture_complete"
                if quality["verdict"] == "passed"
                else "quality_rejected"
            ),
            "boot_id": boot_id,
            "run_id": run_id,
            "frame_count": self.frame_count,
            "quality_verdict": quality["verdict"],
            "firmware_capture": final_status.get("result", {}).get("capture", {}),
            "artifacts": {
                "manifest": "manifest.json",
                "telemetry_binary": "telemetry.bin",
                "telemetry_csv": "telemetry.csv",
                "events": "events.jsonl",
                "commands": "commands.jsonl",
                "quality": "quality.json",
                "checksums": "checksums.sha256",
            },
        }
        checksums = self.writer.finalize(
            quality=quality,
            summary=summary,
            manifest_updates={
                "capture_stop": final_status,
                "completed": True,
            },
        )
        summary["artifacts"] = {
            "directory": str(self.writer.run_directory.resolve()),
            "manifest": str((self.writer.run_directory / "manifest.json").resolve()),
            "telemetry_binary": str(
                (self.writer.run_directory / "telemetry.bin").resolve()
            ),
            "telemetry_csv": str(
                (self.writer.run_directory / "telemetry.csv").resolve()
            ),
            "quality": str((self.writer.run_directory / "quality.json").resolve()),
            "summary": str((self.writer.run_directory / "summary.json").resolve()),
            "checksums": str(
                (self.writer.run_directory / "checksums.sha256").resolve()
            ),
        }
        summary["checksums"] = checksums
        return summary


async def run_passive_capture(
    host: str,
    duration_seconds: float,
    output_root: Path,
) -> dict[str, Any]:
    capture = PassiveCapture(host, duration_seconds, output_root)
    try:
        return await capture.run()
    except BaseException as error:
        if isinstance(error, ProtocolError) and str(error) not in capture.integrity_errors:
            capture.integrity_errors.append(str(error))
        if capture.writer is not None and not capture.writer.finalized:
            capture.writer.finalize(
                quality={
                    "verdict": "failed",
                    "failure_reasons": ["capture_incomplete"],
                    "integrity_errors": capture.integrity_errors,
                    "sample_count": capture.frame_count,
                },
                summary={
                    "status": "failed",
                    "code": "capture_incomplete",
                    "message": str(error),
                    "frame_count": capture.frame_count,
                },
                manifest_updates={"completed": False, "failure": str(error)},
            )
        raise
