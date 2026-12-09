"""Persistent passive-capture artifacts."""

from __future__ import annotations

import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import struct
import time
from typing import Any

from ..api.protocol import DecodedFrame
from ...lupa_common.checksums import sha256_file
from ...lupa_common.json_io import write_json_atomic

RECORD_HEADER = struct.Struct("<IQQ")


def utc_now_text() -> str:
    return datetime.now(timezone.utc).isoformat()


def write_json(path: Path, value: Any) -> None:
    write_json_atomic(path, value, indent=2)


class ArtifactWriter:
    def __init__(
        self,
        output_root: Path,
        run_id: str,
        manifest: dict[str, Any],
    ) -> None:
        self.run_directory = output_root / run_id
        self.run_directory.mkdir(parents=True, exist_ok=False)
        self.manifest = dict(manifest)
        self.manifest["run_id"] = run_id
        self.manifest["artifact_format_version"] = 1
        self.manifest["created_utc"] = utc_now_text()

        self._telemetry = (self.run_directory / "telemetry.bin").open("wb")
        self._events = (self.run_directory / "events.jsonl").open(
            "w", encoding="utf-8", newline="\n"
        )
        self._commands = (self.run_directory / "commands.jsonl").open(
            "w", encoding="utf-8", newline="\n"
        )
        self._csv_file = (self.run_directory / "telemetry.csv").open(
            "w", encoding="utf-8", newline=""
        )
        self._csv: csv.DictWriter[str] | None = None
        self.frame_count = 0
        self.finalized = False
        write_json(self.run_directory / "manifest.json", self.manifest)

    def log_command(self, entry: dict[str, Any]) -> None:
        self._commands.write(json.dumps(entry, sort_keys=True) + "\n")
        self._commands.flush()

    def log_event(self, entry: dict[str, Any]) -> None:
        self._events.write(json.dumps(entry, sort_keys=True) + "\n")
        self._events.flush()

    def write_frame(
        self,
        frame: DecodedFrame,
        *,
        host_monotonic_ns: int | None = None,
        host_utc_ns: int | None = None,
    ) -> None:
        monotonic_ns = host_monotonic_ns or time.perf_counter_ns()
        utc_ns = host_utc_ns or time.time_ns()
        self._telemetry.write(
            RECORD_HEADER.pack(len(frame.raw), monotonic_ns, utc_ns)
        )
        self._telemetry.write(frame.raw)

        row = frame.to_dict()
        row["host_monotonic_ns"] = monotonic_ns
        row["host_utc_ns"] = utc_ns
        if self._csv is None:
            self._csv = csv.DictWriter(self._csv_file, fieldnames=list(row))
            self._csv.writeheader()
        self._csv.writerow(row)
        self.frame_count += 1

    def write_invalid_frame(
        self,
        raw: bytes,
        *,
        host_monotonic_ns: int | None = None,
        host_utc_ns: int | None = None,
    ) -> None:
        monotonic_ns = host_monotonic_ns or time.perf_counter_ns()
        utc_ns = host_utc_ns or time.time_ns()
        self._telemetry.write(RECORD_HEADER.pack(len(raw), monotonic_ns, utc_ns))
        self._telemetry.write(raw)
        self._telemetry.flush()

    def finalize(
        self,
        *,
        quality: dict[str, Any],
        summary: dict[str, Any],
        manifest_updates: dict[str, Any] | None = None,
    ) -> dict[str, str]:
        if self.finalized:
            return {}
        for handle in (
            self._telemetry,
            self._events,
            self._commands,
            self._csv_file,
        ):
            handle.flush()
            handle.close()
        self.finalized = True

        if manifest_updates:
            self.manifest.update(manifest_updates)
        self.manifest["finalized_utc"] = utc_now_text()
        self.manifest["frame_count"] = self.frame_count
        write_json(self.run_directory / "manifest.json", self.manifest)
        write_json(self.run_directory / "quality.json", quality)
        write_json(self.run_directory / "summary.json", summary)

        checksums: dict[str, str] = {}
        artifact_paths = sorted(
            path
            for path in self.run_directory.iterdir()
            if path.is_file() and path.name != "checksums.sha256"
        )
        with (self.run_directory / "checksums.sha256").open(
            "w", encoding="ascii", newline="\n"
        ) as output:
            for path in artifact_paths:
                digest = sha256_file(path)
                checksums[path.name] = digest
                output.write(f"{digest}  {path.name}\n")
        return checksums
