from __future__ import annotations

import struct
import unittest

from tools.device_control.api.shot import decode_snapshot, CHANNELS, SNAP_HEADER_SIZE


def build_snapshot(samples, *, snap_version=2, n_channels=None, shot_id=7,
                   period_ms=100, brew_profile=0, final_phase=2, abort_reason=1,
                   brew_target=9.0, peak=9.4, volume=36.0, preinfuse_ms=1800,
                   start_us=1_000_000, end_us=31_000_000):
    if n_channels is None:
        n_channels = len(CHANNELS)
    active = CHANNELS[:n_channels]
    header = struct.pack(
        "<4sBBHHBBBBHIQQfffI",
        b"LSNP", snap_version, n_channels, len(samples), period_ms,
        brew_profile, final_phase, abort_reason, 0, 0,
        shot_id, start_us, end_us, brew_target, peak, volume, preinfuse_ms,
    )
    header += b"\x00" * (SNAP_HEADER_SIZE - len(header))
    body = b""
    for row in samples:
        vals = []
        for name, scale in active:
            vals.append(int(round(row[name] * scale)))
        body += struct.pack("<%dh" % n_channels, *vals)
    return header + body


class ShotSnapshotTests(unittest.TestCase):
    def test_roundtrip_decode_v3(self) -> None:
        samples = [
            {"command_bar": 10.0, "pressure_bar": 5.8, "feasible_ref_bar": 8.0,
             "compliance_ml_bar": 4.9, "conductance_ml_s_bar": 0.20, "duty": 0.94,
             "flow1_ml_s": 4.5, "integrator_ml_s": 5.6, "qff_g_ml_s": 1.6},
            {"command_bar": 10.0, "pressure_bar": 8.9, "feasible_ref_bar": 9.0,
             "compliance_ml_bar": 0.5, "conductance_ml_s_bar": 0.30, "duty": 0.62,
             "flow1_ml_s": 2.8, "integrator_ml_s": -1.2, "qff_g_ml_s": 1.8},
        ]
        blob = build_snapshot(samples, snap_version=3, n_channels=9)
        snap = decode_snapshot(blob)
        self.assertEqual(snap["meta"]["snap_version"], 3)
        self.assertEqual(len(snap["meta"]["channels"]), 9)
        self.assertEqual(snap["meta"]["channels"][-2], "integrator_ml_s")
        self.assertEqual(snap["meta"]["channels"][-1], "qff_g_ml_s")
        self.assertAlmostEqual(snap["samples"][1]["integrator_ml_s"], -1.2, places=2)
        self.assertAlmostEqual(snap["samples"][0]["qff_g_ml_s"], 1.6, places=2)
        self.assertAlmostEqual(snap["samples"][0]["flow1_ml_s"], 4.5, places=2)

    def test_roundtrip_decode_v4(self) -> None:
        samples = [
            {"command_bar": 10.0, "pressure_bar": 9.9, "feasible_ref_bar": 10.0,
             "compliance_ml_bar": 0.5, "conductance_ml_s_bar": 0.30, "duty": 0.62,
             "flow1_ml_s": 2.8, "integrator_ml_s": 1.2, "qff_g_ml_s": 1.8,
             "flow2_ml_s": 0.4, "condition_code": 0},
            {"command_bar": 10.0, "pressure_bar": 10.6, "feasible_ref_bar": 10.0,
             "compliance_ml_bar": 0.4, "conductance_ml_s_bar": 0.31, "duty": 0.55,
             "flow1_ml_s": 3.1, "integrator_ml_s": 1.4, "qff_g_ml_s": 1.9,
             "flow2_ml_s": 1.6, "condition_code": 2},
        ]
        blob = build_snapshot(samples, snap_version=4, n_channels=11)
        snap = decode_snapshot(blob)
        self.assertEqual(snap["meta"]["snap_version"], 4)
        self.assertEqual(len(snap["meta"]["channels"]), 11)
        self.assertEqual(snap["meta"]["channels"][-2], "flow2_ml_s")
        self.assertEqual(snap["meta"]["channels"][-1], "condition_code")
        self.assertAlmostEqual(snap["samples"][0]["flow2_ml_s"], 0.4, places=2)
        self.assertAlmostEqual(snap["samples"][1]["flow2_ml_s"], 1.6, places=2)
        self.assertEqual(round(snap["samples"][1]["condition_code"]), 2)

    def test_roundtrip_decode_v2(self) -> None:
        samples = [
            {"command_bar": 3.0, "pressure_bar": 0.5, "feasible_ref_bar": 0.5,
             "compliance_ml_bar": 0.3, "conductance_ml_s_bar": 0.1, "duty": 1.0,
             "flow1_ml_s": 7.2},
            {"command_bar": 3.0, "pressure_bar": 2.9, "feasible_ref_bar": 3.0,
             "compliance_ml_bar": 0.8, "conductance_ml_s_bar": 0.22, "duty": 0.55,
             "flow1_ml_s": 4.1},
            {"command_bar": 9.0, "pressure_bar": 8.9, "feasible_ref_bar": 9.0,
             "compliance_ml_bar": 0.9, "conductance_ml_s_bar": 0.20, "duty": 0.62,
             "flow1_ml_s": 3.8},
        ]
        blob = build_snapshot(samples, snap_version=2, n_channels=7)
        snap = decode_snapshot(blob)
        self.assertEqual(snap["meta"]["snap_version"], 2)
        self.assertEqual(snap["meta"]["shot_id"], 7)
        self.assertEqual(snap["meta"]["sample_count"], 3)
        self.assertEqual(snap["meta"]["final_phase"], "regulate")
        self.assertEqual(snap["meta"]["abort_reason"], "lever_release")
        self.assertEqual(snap["meta"]["channels"][-1], "flow1_ml_s")
        self.assertEqual(len(snap["meta"]["channels"]), 7)
        self.assertAlmostEqual(snap["meta"]["brew_target_bar"], 9.0, places=3)
        self.assertEqual(len(snap["samples"]), 3)
        self.assertAlmostEqual(snap["samples"][2]["pressure_bar"], 8.9, places=2)
        self.assertAlmostEqual(snap["samples"][1]["duty"], 0.55, places=3)
        self.assertAlmostEqual(snap["samples"][0]["command_bar"], 3.0, places=3)
        self.assertAlmostEqual(snap["samples"][0]["flow1_ml_s"], 7.2, places=2)
        self.assertAlmostEqual(snap["samples"][2]["flow1_ml_s"], 3.8, places=2)

    def test_decimated_snapshot_timebase(self) -> None:
        # audit-capture-tail: a long shot is retained via adaptive decimation -> the firmware
        # doubles period_ms (100 -> 200 -> ...). The host derives t_s from period_ms, so a decimated
        # snapshot must decode with correctly-scaled timestamps and no truncation.
        samples = [
            {"command_bar": 10.0, "pressure_bar": 9.8 + 0.01 * i, "feasible_ref_bar": 10.0,
             "compliance_ml_bar": 1.0, "conductance_ml_s_bar": 0.3, "duty": 0.6,
             "flow1_ml_s": 2.5, "integrator_ml_s": 4.0, "qff_g_ml_s": 3.0}
            for i in range(5)
        ]
        blob = build_snapshot(samples, snap_version=3, n_channels=9, period_ms=200)
        snap = decode_snapshot(blob)
        self.assertEqual(snap["meta"]["period_ms"], 200)
        self.assertEqual(len(snap["samples"]), 5)
        # t_s must reflect the 200 ms (decimated) period, not a hardcoded 100 ms
        self.assertAlmostEqual(snap["samples"][0]["t_s"], 0.0, places=3)
        self.assertAlmostEqual(snap["samples"][1]["t_s"], 0.2, places=3)
        self.assertAlmostEqual(snap["samples"][4]["t_s"], 0.8, places=3)

    def test_roundtrip_decode_v1_backward_compat(self) -> None:
        samples = [
            {"command_bar": 3.0, "pressure_bar": 0.5, "feasible_ref_bar": 0.5,
             "compliance_ml_bar": 0.3, "conductance_ml_s_bar": 0.1, "duty": 1.0},
            {"command_bar": 9.0, "pressure_bar": 8.9, "feasible_ref_bar": 9.0,
             "compliance_ml_bar": 0.9, "conductance_ml_s_bar": 0.20, "duty": 0.62},
        ]
        blob = build_snapshot(samples, snap_version=1, n_channels=6)
        snap = decode_snapshot(blob)
        self.assertEqual(snap["meta"]["snap_version"], 1)
        self.assertEqual(len(snap["meta"]["channels"]), 6)
        self.assertNotIn("flow1_ml_s", snap["meta"]["channels"])
        self.assertEqual(len(snap["samples"]), 2)
        self.assertNotIn("flow1_ml_s", snap["samples"][0])
        self.assertAlmostEqual(snap["samples"][1]["pressure_bar"], 8.9, places=2)
        self.assertAlmostEqual(snap["samples"][0]["duty"], 1.0, places=3)

    def test_bad_magic_rejected(self) -> None:
        blob = bytearray(build_snapshot([]))
        blob[0] = ord("X")
        with self.assertRaises(ValueError):
            decode_snapshot(bytes(blob))

    def test_truncated_rejected(self) -> None:
        samples = [{"command_bar": 1.0, "pressure_bar": 1.0, "feasible_ref_bar": 1.0,
                    "compliance_ml_bar": 0.3, "conductance_ml_s_bar": 0.1, "duty": 0.5,
                    "flow1_ml_s": 5.0}]
        blob = build_snapshot(samples, n_channels=7)
        with self.assertRaises(ValueError):
            decode_snapshot(blob[:-4])


if __name__ == "__main__":
    unittest.main()
