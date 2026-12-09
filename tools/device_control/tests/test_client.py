from __future__ import annotations

import json
from pathlib import Path
import secrets
import unittest

from tools.device_control.api.client import make_request, reconcile_capture


class ImportTests(unittest.TestCase):
    def test_platformio_hook_does_not_shadow_stdlib_secrets(self) -> None:
        repository_hook = Path(__file__).parents[3] / "secrets.py"
        self.assertTrue(callable(secrets.token_bytes))
        self.assertNotEqual(
            Path(secrets.__file__).resolve(),
            repository_hook.resolve(),
        )


class RequestTests(unittest.TestCase):
    def test_same_id_and_content_are_byte_identical(self) -> None:
        first, first_object = make_request(
            "capture.start",
            {"maximum_duration_ms": 300000},
            request_id="fixed-id",
        )
        second, second_object = make_request(
            "capture.start",
            {"maximum_duration_ms": 300000},
            request_id="fixed-id",
        )
        self.assertEqual(first, second)
        self.assertEqual(first_object, second_object)
        self.assertEqual(json.loads(first)["request_id"], "fixed-id")

    def test_different_content_with_same_id_is_detectable(self) -> None:
        first, _ = make_request(
            "capture.start",
            {"maximum_duration_ms": 1000},
            request_id="fixed-id",
        )
        second, _ = make_request(
            "capture.start",
            {"maximum_duration_ms": 2000},
            request_id="fixed-id",
        )
        self.assertNotEqual(first, second)


class ReconciliationTests(unittest.TestCase):
    def status(self, boot_id: str, run_id: str, phase: str):
        return {
            "boot_id": boot_id,
            "result": {"capture": {"run_id": run_id, "phase": phase}},
        }

    def test_active_completed_reboot_and_lost(self) -> None:
        self.assertEqual(
            reconcile_capture("boot", "run", self.status("boot", "run", "active")),
            "active",
        )
        self.assertEqual(
            reconcile_capture(
                "boot", "run", self.status("boot", "run", "completed")
            ),
            "completed",
        )
        self.assertEqual(
            reconcile_capture("boot", "run", self.status("new", "run", "active")),
            "rebooted",
        )
        self.assertEqual(
            reconcile_capture("boot", "run", self.status("boot", "other", "active")),
            "lost",
        )


if __name__ == "__main__":
    unittest.main()
