from __future__ import annotations

import struct
import unittest

from tools.device_control.api.shot import decode_snapshot, CHANNELS, SNAP_HEADER_SIZE
from tools.device_control.artifacts.shot_score import score


def build(samples, *, snap_version=4, n_channels=11, brew_profile=0, brew_target=10.0, peak=10.5,
          volume=36.0, period_ms=100, abort_reason=1, start_us=1_000_000, end_us=35_000_000):
    active = CHANNELS[:n_channels]
    header = struct.pack(
        "<4sBBHHBBBBHIQQfffI",
        b"LSNP", snap_version, n_channels, len(samples), period_ms,
        brew_profile, 2, abort_reason, 0, 0,
        7, start_us, end_us, brew_target, peak, volume, 1800,
    )
    header += b"\x00" * (SNAP_HEADER_SIZE - len(header))
    body = b""
    for row in samples:
        vals = [int(round(row[name] * scale)) for name, scale in active]
        body += struct.pack("<%dh" % n_channels, *vals)
    return header + body


def _row(cmd, p, cond=0, flow2=0.3):
    return {"command_bar": cmd, "pressure_bar": p, "feasible_ref_bar": cmd,
            "compliance_ml_bar": 0.4, "conductance_ml_s_bar": 0.3, "duty": 0.5,
            "flow1_ml_s": 2.5, "integrator_ml_s": 1.0, "qff_g_ml_s": 1.5,
            "flow2_ml_s": flow2, "condition_code": cond}


class TestShotScore(unittest.TestCase):
    def test_good_shot(self):
        # 3 s bloom at 3, then a flat 10-bar hold near command, condition normal
        samples = [_row(3.0, 3.0) for _ in range(30)] + [_row(10.0, 10.0 + 0.05 * ((i % 3) - 1))
                                                         for i in range(120)]
        r = score(decode_snapshot(build(samples, peak=10.4)))
        self.assertEqual(r["verdict"], "good", msg=r)
        self.assertLess(r["settled_rms_bar"], 0.3)
        self.assertIsNotNone(r["charge_time_s"])
        self.assertGreater(r["opv_headroom_bar"], 0.0)

    def test_channeling_flagged(self):
        samples = [_row(3.0, 3.0) for _ in range(30)] + \
                  [_row(10.0, 10.0, cond=3, flow2=2.0) for _ in range(120)]
        r = score(decode_snapshot(build(samples)))
        self.assertIn("channeling", (r["condition_summary"] or {}))
        self.assertGreater(r["channeling_frac"], 0.5)
        self.assertEqual(r["verdict"], "poor", msg=r)

    def test_over_opv_poor(self):
        samples = [_row(10.0, 12.0) for _ in range(120)]
        r = score(decode_snapshot(build(samples, peak=12.0)))
        self.assertEqual(r["verdict"], "poor", msg=r)
        self.assertLess(r["opv_headroom_bar"], 0.0)

    def test_v3_snapshot_no_condition(self):
        # a v3 snapshot has no condition_code channel -> scorer still works, condition_summary None
        samples = [{k: v for k, v in _row(10.0, 10.0).items() if k not in ("flow2_ml_s", "condition_code")}
                   for _ in range(120)]
        r = score(decode_snapshot(build(samples, snap_version=3, n_channels=9)))
        self.assertIsNone(r["condition_summary"])
        self.assertIsNotNone(r["settled_rms_bar"])


if __name__ == "__main__":
    unittest.main()
