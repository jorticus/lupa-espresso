"""High-level live-device control session."""

from __future__ import annotations

from typing import Any

from .client import ApiClient


class LupaSession:
    """One control-WebSocket connection with typed lifecycle methods."""

    def __init__(self, host: str, **client_options: Any) -> None:
        self.host = host
        self.client_options = client_options
        self._client: ApiClient | None = None

    async def __aenter__(self) -> "LupaSession":
        self._client = ApiClient(self.host, **self.client_options)
        await self._client.__aenter__()
        return self

    async def __aexit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        if self._client is not None:
            await self._client.__aexit__(exc_type, exc, traceback)
            self._client = None

    def _require_client(self) -> ApiClient:
        if self._client is None:
            raise RuntimeError("LupaSession is not connected")
        return self._client

    async def capabilities(self) -> dict[str, Any]:
        return await self._require_client().command("capabilities.get")

    async def status(self) -> dict[str, Any]:
        return await self._require_client().command("status.get")

    async def clock_ping(self) -> dict[str, Any]:
        return await self._require_client().clock_ping()

    async def start_capture(self, duration_seconds: float) -> dict[str, Any]:
        return await self._require_client().command(
            "capture.start",
            {
                "maximum_duration_ms": int(duration_seconds * 1000),
                "channels": "all",
                "nominal_rate_hz": 10,
            },
        )

    async def stop_capture(self, run_id: str, reason: str = "host_request") -> dict[str, Any]:
        return await self._require_client().command(
            "capture.stop",
            {"run_id": run_id, "reason": reason},
        )

    async def capture_status(self) -> dict[str, Any]:
        return await self._require_client().command("capture.status")
