"""Per-shot in-RAM snapshot pull + decode for the adaptive controller.

Mirrors firmware src/Capture.{h,cpp}. The firmware auto-captures every shot into a compact
in-RAM wire blob (LSNP), pulled here over the automation WebSocket API after the shot, decoded to
a structured artifact (snapshot.json + snapshot.csv) for offline analysis + tuning feedback.
"""

from __future__ import annotations

import json
import struct
from pathlib import Path
from typing import Any

from .client import ApiClient, ConnectionFailure
from .paging import pull_binary

SNAP_MAGIC = b"LSNP"
SNAP_HEADER_SIZE = 64

# Fixed channel order + dequant scales (must match Capture.h).
# flow1_ml_s; snap_version 3 appends integrator_ml_s + qff_g_ml_s (S43k causal diagnostics);
# snap_version 4 appends flow2_ml_s (OPV return -> net group volume/OPV visibility) + condition_code
# (0 normal / 1 no-puck / 2 blocked-too-tight / 3 channeling; the cascade abnormal-condition observer).
# The wire header (byte 5) carries the actual channel COUNT, so every version decodes against this list
# by slicing to the count on the wire.
CHANNELS = [
    ("command_bar", 1000.0),
    ("pressure_bar", 1000.0),
    ("feasible_ref_bar", 1000.0),
    ("compliance_ml_bar", 1000.0),
    ("conductance_ml_s_bar", 1000.0),
    ("duty", 10000.0),
    ("flow1_ml_s", 1000.0),
    ("integrator_ml_s", 1000.0),
    ("qff_g_ml_s", 1000.0),
    ("flow2_ml_s", 1000.0),
    ("condition_code", 1.0),
]
PHASE_NAMES = {0: "inactive", 1: "fill", 2: "regulate"}
ABORT_NAMES = {0: "none", 1: "lever_release", 2: "pressure_invalid", 3: "other"}


def decode_snapshot(blob: bytes) -> dict[str, Any]:
    if len(blob) < SNAP_HEADER_SIZE:
        raise ValueError(f"snapshot too small: {len(blob)} bytes")
    if blob[0:4] != SNAP_MAGIC:
        raise ValueError("bad snapshot magic (expected LSNP)")
    (magic, snap_version, channels, sample_count, period_ms,
     brew_profile, final_phase, abort_reason, _pad0, _pad1,
     shot_id, start_us, end_us,
     brew_target_bar, peak_pressure_bar, final_volume_ml, preinfuse_ms) = struct.unpack_from(
        "<4sBBHHBBBBHIQQfffI", blob, 0)
    if channels < 1 or channels > len(CHANNELS):
        raise ValueError(f"unexpected channel count {channels} (host supports up to {len(CHANNELS)})")
    active_channels = CHANNELS[:channels]

    data_off = SNAP_HEADER_SIZE
    need = data_off + sample_count * channels * 2
    if len(blob) < need:
        raise ValueError(f"snapshot truncated: need {need}, have {len(blob)}")

    samples = []
    for i in range(sample_count):
        base = data_off + i * channels * 2
        raw = struct.unpack_from("<%dh" % channels, blob, base)
        row = {"t_s": round(i * period_ms / 1000.0, 3)}
        for (name, scale), v in zip(active_channels, raw):
            row[name] = round(v / scale, 4)
        samples.append(row)

    meta = {
        "snap_version": snap_version,
        "shot_id": shot_id,
        "sample_count": sample_count,
        "period_ms": period_ms,
        "brew_profile": brew_profile,
        "final_phase": PHASE_NAMES.get(final_phase, final_phase),
        "abort_reason": ABORT_NAMES.get(abort_reason, abort_reason),
        "start_us": start_us,
        "end_us": end_us,
        "duration_s": round((end_us - start_us) / 1e6, 3) if end_us >= start_us else None,
        "brew_target_bar": round(brew_target_bar, 3),
        "peak_pressure_bar": round(peak_pressure_bar, 3),
        "final_volume_ml": round(final_volume_ml, 2),
        "preinfuse_ms": preinfuse_ms,
        "channels": [name for name, _ in active_channels],
    }
    return {"meta": meta, "samples": samples}


def _write_artifact(snapshot: dict[str, Any], output: Path) -> dict[str, Any]:
    output = Path(output)
    shot_id = snapshot["meta"]["shot_id"]
    run_dir = output / f"shot_{shot_id:06d}"
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "snapshot.json").write_text(
        json.dumps(snapshot, indent=2), encoding="utf-8")
    # CSV
    import csv
    cols = ["t_s"] + list(snapshot["meta"]["channels"])
    with (run_dir / "snapshot.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for row in snapshot["samples"]:
            w.writerow(row)
    return {"directory": str(run_dir.resolve()),
            "snapshot_json": str((run_dir / "snapshot.json").resolve()),
            "snapshot_csv": str((run_dir / "snapshot.csv").resolve())}


async def shot_status(host: str) -> dict[str, Any]:
    async with ApiClient(host) as client:
        response = await client.command("shot.status")
        return response.get("result", {})


async def pull_shot(host: str, output: Path, description: str | None = None) -> dict[str, Any]:
    async with ApiClient(host) as client:
        status = await client.command("shot.status")
        result = status.get("result", {})
        if not result.get("has_snapshot"):
            return {"status": "no_snapshot", "code": "no_snapshot",
                    "message": "no frozen shot snapshot on device", "shot_status": result}
        total = int(result.get("length", 0))
        # Paged byte-range pull (the firmware Mongoose heap is 4 KB, so the snapshot is sent
        # in CHUNK_SIZE windows). Loop until we have the whole blob.
        buf = await pull_binary(
            client,
            pull_command="shot.snapshot",
            total_length=total,
            max_pages=256,
        )
        snapshot = decode_snapshot(bytes(buf))
        if description:
            snapshot["meta"]["operator_description"] = description
        artifacts = _write_artifact(snapshot, output)
        return {"status": "success", "code": "shot_pulled",
                "shot_id": snapshot["meta"]["shot_id"],
                "meta": snapshot["meta"], "artifacts": artifacts}
