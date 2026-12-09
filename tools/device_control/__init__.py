"""Live Lupa device control, capture, and artifact package."""

import importlib.machinery
import importlib.util
import sys
import sysconfig


def _load_stdlib_secrets() -> None:
    """Prevent the PlatformIO secrets.py hook from shadowing the stdlib module."""
    if "secrets" in sys.modules:
        return

    spec = importlib.machinery.PathFinder.find_spec(
        "secrets",
        [sysconfig.get_path("stdlib")],
    )
    if spec is None or spec.loader is None:
        raise ImportError(
            "could not locate the Python standard-library secrets module"
        )

    module = importlib.util.module_from_spec(spec)
    sys.modules["secrets"] = module
    spec.loader.exec_module(module)


_load_stdlib_secrets()

from .api.protocol import (
    API_VERSION,
    FRAME_SIZE,
    SCHEMA_VERSION,
    TelemetryFrame,
    decode_frame,
)
from .api.session import LupaSession
from .api.telemetry import CaptureStream
from .api.paging import pull_binary

__all__ = [
    "API_VERSION",
    "FRAME_SIZE",
    "SCHEMA_VERSION",
    "TelemetryFrame",
    "LupaSession",
    "CaptureStream",
    "pull_binary",
    "decode_frame",
]
