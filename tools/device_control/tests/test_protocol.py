from __future__ import annotations

import unittest

from tools.device_control.api.protocol import (
    FRAME_SIZE,
    BootChangedError,
    FrameCrcError,
    FrameSizeError,
    FrameVersionError,
    RunChangedError,
    SequenceError,
    SequenceTracker,
    TelemetryFrame,
    DecodedFrame,
    build_frame_for_test,
    decode_frame,
)


GOLDEN_FRAME = build_frame_for_test(
    {
        "boot_id": 0x0102030405060708,
        "run_id": 0x1112131415161718,
        "acquisition_sequence": 41,
        "capture_sequence": 43,
        "pressure_raw_counts": -123456,
        "pressure_raw_absolute_bar": 1.25,
        "rtd1_filtered_temperature_c": 114.25,
        "rtd2_filtered_temperature_c": 119.75,
        "machine_state": 3,
        "pump_delivery_quality": 1,
    }
)


class GoldenTelemetryTests(unittest.TestCase):
    def test_decoded_frame_alias_is_typed(self) -> None:
        frame = decode_frame(GOLDEN_FRAME)
        self.assertIsInstance(frame, TelemetryFrame)
        self.assertIs(DecodedFrame, TelemetryFrame)

    def test_golden_frame_decodes_exact_fields(self) -> None:
        self.assertEqual(len(GOLDEN_FRAME), FRAME_SIZE)
        frame = decode_frame(GOLDEN_FRAME)
        self.assertEqual(frame.boot_id, 0x0102030405060708)
        self.assertEqual(frame.run_id, 0x1112131415161718)
        self.assertEqual(frame.acquisition_sequence, 41)
        self.assertEqual(frame.capture_sequence, 43)
        self.assertEqual(frame.values["pressure_raw_counts"], -123456)
        self.assertAlmostEqual(frame.values["pressure_raw_absolute_bar"], 1.25)
        self.assertAlmostEqual(frame.values["rtd1_filtered_temperature_c"], 114.25)
        self.assertAlmostEqual(frame.values["rtd2_filtered_temperature_c"], 119.75)
        self.assertEqual(frame.values["machine_state"], 3)
        self.assertEqual(frame.values["pump_delivery_quality"], 1)

    def test_crc_failure_is_rejected(self) -> None:
        damaged = bytearray(GOLDEN_FRAME)
        damaged[-1] ^= 0x01
        with self.assertRaises(FrameCrcError):
            decode_frame(bytes(damaged))

    def test_exact_size_is_required(self) -> None:
        with self.assertRaises(FrameSizeError):
            decode_frame(GOLDEN_FRAME[:-1])
        with self.assertRaises(FrameSizeError):
            decode_frame(GOLDEN_FRAME + b"\0")

    def test_version_failure_is_rejected(self) -> None:
        damaged = bytearray(GOLDEN_FRAME)
        damaged[5] = 99
        with self.assertRaises(FrameVersionError):
            decode_frame(bytes(damaged))


class SequenceTests(unittest.TestCase):
    def make_frame(
        self,
        acquisition: int,
        telemetry: int,
        timestamp: int,
        *,
        boot_id: int = 1,
        run_id: int = 2,
    ):
        return decode_frame(
            build_frame_for_test(
                {
                    "boot_id": boot_id,
                    "run_id": run_id,
                    "acquisition_sequence": acquisition,
                    "capture_sequence": telemetry,
                    "sampler_timestamp_us": timestamp,
                }
            )
        )

    def test_gaps_are_reported_and_regressions_fail(self) -> None:
        tracker = SequenceTracker(expected_boot_id=1, expected_run_id=2)
        self.assertEqual(tracker.observe(self.make_frame(1, 1, 100)), [])
        gaps = tracker.observe(self.make_frame(3, 4, 200))
        self.assertEqual([(gap.kind, gap.missing) for gap in gaps], [
            ("acquisition", 1),
            ("telemetry", 2),
        ])
        with self.assertRaises(SequenceError):
            tracker.observe(self.make_frame(3, 5, 300))

    def test_strict_gap_mode_fails(self) -> None:
        tracker = SequenceTracker(strict_gaps=True)
        tracker.observe(self.make_frame(1, 1, 100))
        with self.assertRaises(SequenceError):
            tracker.observe(self.make_frame(2, 3, 200))

    def test_boot_and_run_changes_fail(self) -> None:
        tracker = SequenceTracker(expected_boot_id=1, expected_run_id=2)
        tracker.observe(self.make_frame(1, 1, 100))
        with self.assertRaises(BootChangedError):
            tracker.observe(self.make_frame(2, 2, 200, boot_id=3))

        tracker = SequenceTracker(expected_boot_id=1, expected_run_id=2)
        tracker.observe(self.make_frame(1, 1, 100))
        with self.assertRaises(RunChangedError):
            tracker.observe(self.make_frame(2, 2, 200, run_id=4))


if __name__ == "__main__":
    unittest.main()
