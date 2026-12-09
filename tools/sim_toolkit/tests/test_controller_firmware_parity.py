"""Golden trace and source-constant parity for the CascadeController twin."""

import json
import re
import unittest
from pathlib import Path

from tools.sim_toolkit.controller import cascade_controller_ref as controller_ref

CascadeController = controller_ref.CascadeController


TEST_DIR = Path(__file__).resolve().parent
SIM_DIR = TEST_DIR.parent
REPO_ROOT = SIM_DIR.parents[1]


class TestControllerFirmwareParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden_path = SIM_DIR / "fixtures" / "cascade_golden.json"
        cls.golden = json.loads(cls.golden_path.read_text(encoding="utf-8"))
        cls.firmware = (REPO_ROOT / "src" / "CascadeController.h").read_text(encoding="utf-8")

    def test_python_golden_pressure_step(self):
        controller = CascadeController()
        controller.reset(self.golden["initial_pressure_bar"])
        controller.handoff(
            self.golden["initial_pressure_bar"],
            self.golden["handoff_duty"],
            self.golden["handoff_flow_ml_s"],
        )
        measured_pressure = self.golden["initial_pressure_bar"]
        trace = []
        for i in range(len(self.golden["trace"])):
            measured_pressure = self.golden["initial_pressure_bar"] + i * 0.15
            duty = controller.tick(
                self.golden["command_bar"],
                measured_pressure,
                self.golden["handoff_flow_ml_s"],
                self.golden["dt_s"],
            )
            trace.append([
                round(duty, 6),
                round(controller.feasibleReference(), 6),
                round(controller.flowSetpoint(), 6),
                round(controller.integ_o, 6),
            ])
        self.assertEqual(trace, self.golden["trace"])

    def test_firmware_constants_match_twin(self):
        patterns = {
            "QMAX_A": r"static constexpr float QMAX_A = ([0-9.]+)f;",
            "QMAX_B": r"static constexpr float QMAX_B = ([0-9.]+)f;",
            "kp_o": r"float kp_o = ([0-9.]+)f;",
            "ki_o": r"float ki_o = ([0-9.]+)f;",
            "q_max": r"float q_max = ([0-9.]+)f;",
            "ff_gain": r"float ff_gain = ([0-9.]+)f;",
        }
        for name, pattern in patterns.items():
            match = re.search(pattern, self.firmware)
            self.assertIsNotNone(match, msg="Missing firmware constant " + name)
            firmware_value = float(match.group(1))
            twin_value = getattr(CascadeController(), name if name not in ("QMAX_A", "QMAX_B") else "_unused", None)
            if name == "QMAX_A":
                twin_value = controller_ref.QMAX_A
            elif name == "QMAX_B":
                twin_value = controller_ref.QMAX_B
            else:
                twin_value = getattr(CascadeController(), name)
            self.assertAlmostEqual(firmware_value, twin_value, places=6)

    def test_flow_mode_bounds_command_and_restarts_pressure_approach(self):
        controller = CascadeController()
        controller.reset(8.0)
        controller.approach_t = 3.0

        controller.tickFlow(
            controller.q_max * 2.0,
            8.0,
            1.0,
            12.0,
            0.5,
        )

        self.assertEqual(controller.approach_t, 0.0)
        self.assertLessEqual(controller.flowSetpoint(), controller.q_max)

        controller.reset(8.0)
        controller.tickFlow(
            -10.0,
            8.0,
            0.5,
            12.0,
            0.1,
        )
        self.assertGreaterEqual(controller.flowSetpoint(), 0.0)

        median_controller = CascadeController(p_med_n=20)
        median_controller.reset(8.0)
        for pressure in range(20):
            median_controller.tickFlow(
                1.0,
                8.0 + pressure * 0.01,
                1.0,
                12.0,
                0.1,
            )
        self.assertLessEqual(
            len(median_controller.p_hist),
            8,
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
