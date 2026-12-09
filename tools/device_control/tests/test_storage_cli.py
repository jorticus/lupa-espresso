from __future__ import annotations

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import shutil
import unittest
from unittest.mock import AsyncMock, patch

from tools.device_control.__main__ import build_parser, main
from tools.device_control.api.protocol import build_frame_for_test, decode_frame
from tools.device_control.artifacts.storage import ArtifactWriter


class StorageTests(unittest.TestCase):
    output_root = Path("tools/device_control/tests/.artifact-test")

    def setUp(self) -> None:
        if self.output_root.exists():
            shutil.rmtree(self.output_root)
        self.output_root.mkdir()

    def tearDown(self) -> None:
        if self.output_root.exists():
            shutil.rmtree(self.output_root)

    def test_artifacts_and_checksums_are_written(self) -> None:
        writer = ArtifactWriter(self.output_root, "0000000000000002", {"test": True})
        writer.log_command({"direction": "request"})
        writer.log_event({"event": "capture.started"})
        writer.write_frame(
            decode_frame(
                build_frame_for_test(
                    {
                        "sampler_timestamp_us": 100,
                        "machine_state": 0,
                        "fault_state": 0,
                        "brew_profile": 0,
                    }
                )
            ),
            host_monotonic_ns=200,
            host_utc_ns=300,
        )
        checksums = writer.finalize(
            quality={"verdict": "passed"},
            summary={"status": "success"},
        )
        self.assertIn("telemetry.bin", checksums)
        self.assertTrue((writer.run_directory / "telemetry.csv").is_file())
        self.assertTrue((writer.run_directory / "checksums.sha256").is_file())
        self.assertEqual(
            json.loads((writer.run_directory / "manifest.json").read_text())[
                "frame_count"
            ],
            1,
        )


class CliContractTests(unittest.TestCase):
    def test_read_only_commands_remain(self) -> None:
        help_text = build_parser().format_help()
        for verb in ("capabilities", "status", "capture", "shot-status"):
            self.assertIn(verb, help_text)

    def test_success_prints_exactly_one_json_result(self) -> None:
        output = io.StringIO()
        with patch(
            "tools.device_control.__main__._execute",
            new=AsyncMock(return_value={"status": "success", "code": "ok"}),
        ):
            with redirect_stdout(output):
                exit_code = main(["status", "--host", "lupa.test"])
        self.assertEqual(exit_code, 0)
        lines = output.getvalue().splitlines()
        self.assertEqual(len(lines), 1)
        self.assertEqual(json.loads(lines[0])["code"], "ok")


if __name__ == "__main__":
    unittest.main()
