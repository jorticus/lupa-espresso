"""Streaming binary telemetry subscription."""

from __future__ import annotations

import asyncio
import json
from typing import AsyncIterator, Any

from .client import ConnectionFailure, websocket_url
from .protocol import (
    ProtocolError,
    SequenceTracker,
    TelemetryFrame,
    decode_frame,
)


class CaptureStream:
    """Subscribe to one capture run and yield decoded frames."""

    def __init__(self, host: str, run_id: str, from_sequence: int = 0) -> None:
        self.host = host
        self.run_id = run_id
        self.from_sequence = from_sequence
        self.acknowledgement: dict[str, Any] | None = None
        self._socket: Any = None

    async def __aenter__(self) -> "CaptureStream":
        try:
            import websockets

            self._socket = await websockets.connect(
                websocket_url(self.host, "/api/v1/capture"),
                open_timeout=5,
                close_timeout=2,
                ping_interval=20,
                max_size=4096,
            )
        except Exception as error:
            raise ConnectionFailure(str(error)) from error

        await self._socket.send(
            json.dumps(
                {
                    "api_version": 1,
                    "command": "capture.subscribe",
                    "run_id": self.run_id,
                    "from_sequence": self.from_sequence,
                },
                separators=(",", ":"),
                sort_keys=True,
            )
        )
        message = await asyncio.wait_for(self._socket.recv(), timeout=2)
        if not isinstance(message, str):
            raise ConnectionFailure("binary acknowledgement received on capture subscription")
        self.acknowledgement = json.loads(message)
        if not self.acknowledgement.get("accepted", False):
            raise ConnectionFailure(
                f"telemetry subscribe rejected: {self.acknowledgement.get('code')}"
            )
        return self

    async def __aexit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        if self._socket is not None:
            await self._socket.close()
            self._socket = None

    async def frames(self) -> AsyncIterator[TelemetryFrame]:
        if self._socket is None:
            raise RuntimeError("CaptureStream is not connected")
        while True:
            message = await asyncio.wait_for(self._socket.recv(), timeout=2)
            if isinstance(message, str):
                continue
            yield decode_frame(bytes(message))
