"""Versioned Lupa telemetry wire decoder and integrity tracking."""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
import zlib
from typing import Any

API_VERSION = 1
SCHEMA_VERSION = 3
FRAME_TYPE_SAMPLE = 1
MAGIC = b"LUPA"
HEADER_SIZE = 48
PAYLOAD_SIZE = 316
FRAME_SIZE = HEADER_SIZE + PAYLOAD_SIZE

HEADER_FORMAT = "<4sBBBBHHIQQIIII"
PAYLOAD_FORMAT = "<14Q7Ii12f2H6I8f4B2HIQ6I4f4B"

assert struct.calcsize(HEADER_FORMAT) == HEADER_SIZE
assert struct.calcsize(PAYLOAD_FORMAT) == PAYLOAD_SIZE

HEADER_FIELDS = (
    "magic",
    "api_version",
    "schema_version",
    "frame_type",
    "header_size",
    "total_size",
    "payload_size",
    "flags",
    "boot_id",
    "run_id",
    "acquisition_sequence",
    "capture_sequence",
    "payload_crc32",
    "reserved",
)

PAYLOAD_FIELDS = (
    "sampler_timestamp_us",
    "pressure_timestamp_us",
    "rtd1_timestamp_us",
    "rtd2_timestamp_us",
    "control_timestamp_us",
    "actuator_timestamp_us",
    "flow1_window_start_us",
    "flow1_window_end_us",
    "flow1_first_edge_us",
    "flow1_last_edge_us",
    "flow2_window_start_us",
    "flow2_window_end_us",
    "flow2_first_edge_us",
    "flow2_last_edge_us",
    "acquisition_dt_us",
    "control_dt_us",
    "control_execution_us",
    "missed_sampler_ticks",
    "control_overrun_total",
    "capture_overrun_total",
    "network_drop_total",
    "pressure_raw_counts",
    "pressure_raw_absolute_bar",
    "pressure_filtered_bar",
    "flow1_raw_edge_frequency_hz",
    "flow1_logical_frequency_hz",
    "flow1_calibrated_ml_s",
    "flow1_total_ml",
    "flow2_raw_edge_frequency_hz",
    "flow2_logical_frequency_hz",
    "flow2_calibrated_ml_s",
    "flow2_total_ml",
    "net_flow_ml_s",
    "total_flow_volume_ml",
    "rtd1_raw_code",
    "rtd2_raw_code",
    "flow1_raw_edge_count",
    "flow1_logical_pulse_count",
    "flow1_window_duration_us",
    "flow2_raw_edge_count",
    "flow2_logical_pulse_count",
    "flow2_window_duration_us",
    "rtd1_raw_temperature_c",
    "rtd1_filtered_temperature_c",
    "rtd2_raw_temperature_c",
    "rtd2_filtered_temperature_c",
    "pump_requested_fraction",
    "pump_applied_fraction",
    "heater_requested_fraction",
    "brew_setpoint",
    "machine_state",
    "fault_state",
    "brew_profile",
    "pump_delivery_quality",
    "interlock_flags",
    "output_flags",
    "heater_window_id",
    "heater_window_start_us",
    "heater_scheduled_on_us",
    "heater_period_us",
    "control_sequence",
    "flow1_overflow_total",
    "flow2_overflow_total",
    "state_revision",
    # schema v3: adaptive controller internals
    "brew_command",
    "feasible_ref_bar",
    "compliance_est",
    "conductance_est",
    "brew_phase",
    "brew_submode",
    "reserved_v2_1",
    "reserved_v2_2",
)

FLOAT_FIELDS = (
    PAYLOAD_FIELDS[22:34]
    + PAYLOAD_FIELDS[42:50]
    + ("brew_command", "feasible_ref_bar", "compliance_est", "conductance_est")
)


class ProtocolError(Exception):
    """Base class for telemetry protocol failures."""


class FrameSizeError(ProtocolError):
    pass


class FrameCrcError(ProtocolError):
    pass


class FrameVersionError(ProtocolError):
    pass


class FrameValueError(ProtocolError):
    pass


class SequenceError(ProtocolError):
    pass


class BootChangedError(SequenceError):
    pass


class RunChangedError(SequenceError):
    pass


@dataclass(frozen=True)
class TelemetryFrame:
    values: dict[str, Any]
    raw: bytes

    @property
    def boot_id(self) -> int:
        return int(self.values["boot_id"])

    @property
    def run_id(self) -> int:
        return int(self.values["run_id"])

    @property
    def acquisition_sequence(self) -> int:
        return int(self.values["acquisition_sequence"])

    @property
    def capture_sequence(self) -> int:
        return int(self.values["capture_sequence"])

    @property
    def sampler_timestamp_us(self) -> int:
        return int(self.values["sampler_timestamp_us"])

    def to_dict(self) -> dict[str, Any]:
        result = dict(self.values)
        result["boot_id"] = f"{self.boot_id:016x}"
        result["run_id"] = f"{self.run_id:016x}"
        result["payload_crc32"] = f"{int(self.values['payload_crc32']):08x}"
        result.pop("magic", None)
        return result


DecodedFrame = TelemetryFrame


@dataclass(frozen=True)
class SequenceGap:
    kind: str
    expected: int
    observed: int

    @property
    def missing(self) -> int:
        return self.observed - self.expected


def decode_frame(data: bytes) -> TelemetryFrame:
    if len(data) != FRAME_SIZE:
        raise FrameSizeError(f"expected {FRAME_SIZE} bytes, received {len(data)}")

    header_values = struct.unpack_from(HEADER_FORMAT, data, 0)
    header = dict(zip(HEADER_FIELDS, header_values, strict=True))
    if header["magic"] != MAGIC:
        raise FrameVersionError("invalid telemetry magic")
    if header["api_version"] != API_VERSION:
        raise FrameVersionError(
            f"unsupported API version {header['api_version']}"
        )
    if header["schema_version"] != SCHEMA_VERSION:
        raise FrameVersionError(
            f"unsupported telemetry schema {header['schema_version']}"
        )
    if header["frame_type"] != FRAME_TYPE_SAMPLE:
        raise FrameVersionError(f"unsupported frame type {header['frame_type']}")
    if (
        header["header_size"] != HEADER_SIZE
        or header["payload_size"] != PAYLOAD_SIZE
        or header["total_size"] != FRAME_SIZE
    ):
        raise FrameSizeError("encoded telemetry sizes do not match schema")

    payload = data[HEADER_SIZE:]
    observed_crc = zlib.crc32(payload) & 0xFFFFFFFF
    if observed_crc != header["payload_crc32"]:
        raise FrameCrcError(
            f"payload CRC mismatch: encoded={header['payload_crc32']:08x}, "
            f"computed={observed_crc:08x}"
        )

    payload_values = struct.unpack_from(PAYLOAD_FORMAT, payload, 0)
    values = dict(header)
    values.update(zip(PAYLOAD_FIELDS, payload_values, strict=True))

    for name in FLOAT_FIELDS:
        if not math.isfinite(float(values[name])):
            raise FrameValueError(f"{name} is not finite")
    if int(values["machine_state"]) not in range(15):
        raise FrameValueError("machine_state is outside the firmware enum")
    if int(values["fault_state"]) not in range(8):
        raise FrameValueError("fault_state is outside the Phase 1 enum")
    if int(values["brew_profile"]) not in range(4):
        raise FrameValueError("brew_profile is outside the firmware enum")
    if int(values["pump_delivery_quality"]) not in range(4):
        raise FrameValueError("pump_delivery_quality is invalid")

    return TelemetryFrame(values=values, raw=bytes(data))


class SequenceTracker:
    """Validate boot/run identity and monotonic acquisition/telemetry order."""

    def __init__(
        self,
        *,
        expected_boot_id: int | None = None,
        expected_run_id: int | None = None,
        strict_gaps: bool = False,
    ) -> None:
        self.expected_boot_id = expected_boot_id
        self.expected_run_id = expected_run_id
        self.strict_gaps = strict_gaps
        self.last_acquisition_sequence: int | None = None
        self.last_capture_sequence: int | None = None
        self.last_timestamp_us: int | None = None

    def observe(self, frame: TelemetryFrame) -> list[SequenceGap]:
        if self.expected_boot_id is None:
            self.expected_boot_id = frame.boot_id
        elif frame.boot_id != self.expected_boot_id:
            raise BootChangedError(
                f"boot changed from {self.expected_boot_id:016x} "
                f"to {frame.boot_id:016x}"
            )

        if self.expected_run_id is None:
            self.expected_run_id = frame.run_id
        elif frame.run_id != self.expected_run_id:
            raise RunChangedError(
                f"run changed from {self.expected_run_id:016x} "
                f"to {frame.run_id:016x}"
            )

        gaps: list[SequenceGap] = []
        for kind, previous, observed in (
            (
                "acquisition",
                self.last_acquisition_sequence,
                frame.acquisition_sequence,
            ),
            (
                "telemetry",
                self.last_capture_sequence,
                frame.capture_sequence,
            ),
        ):
            if previous is None:
                continue
            expected = previous + 1
            if observed < expected:
                raise SequenceError(
                    f"{kind} sequence regressed or duplicated: "
                    f"expected >= {expected}, observed {observed}"
                )
            if observed > expected:
                gaps.append(SequenceGap(kind, expected, observed))

        if (
            self.last_timestamp_us is not None
            and frame.sampler_timestamp_us <= self.last_timestamp_us
        ):
            raise SequenceError("sampler timestamp did not increase")

        if self.strict_gaps and gaps:
            gap = gaps[0]
            raise SequenceError(
                f"{gap.kind} sequence gap: expected {gap.expected}, "
                f"observed {gap.observed}"
            )

        self.last_acquisition_sequence = frame.acquisition_sequence
        self.last_capture_sequence = frame.capture_sequence
        self.last_timestamp_us = frame.sampler_timestamp_us
        return gaps


def build_frame_for_test(values: dict[str, Any]) -> bytes:
    """Encode a schema frame for host-side contract tests only."""

    header_defaults: dict[str, Any] = {
        "magic": MAGIC,
        "api_version": API_VERSION,
        "schema_version": SCHEMA_VERSION,
        "frame_type": FRAME_TYPE_SAMPLE,
        "header_size": HEADER_SIZE,
        "total_size": FRAME_SIZE,
        "payload_size": PAYLOAD_SIZE,
        "flags": 0,
        "boot_id": 1,
        "run_id": 2,
        "acquisition_sequence": 1,
        "capture_sequence": 1,
        "payload_crc32": 0,
        "reserved": 0,
    }
    payload_defaults = {name: 0 for name in PAYLOAD_FIELDS}
    header_defaults.update({k: v for k, v in values.items() if k in header_defaults})
    payload_defaults.update({k: v for k, v in values.items() if k in payload_defaults})

    payload = struct.pack(
        PAYLOAD_FORMAT,
        *(payload_defaults[name] for name in PAYLOAD_FIELDS),
    )
    header_defaults["payload_crc32"] = zlib.crc32(payload) & 0xFFFFFFFF
    header = struct.pack(
        HEADER_FORMAT,
        *(header_defaults[name] for name in HEADER_FIELDS),
    )
    return header + payload
