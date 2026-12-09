"""Async JSON control client with exact-request retry semantics."""

from __future__ import annotations

import asyncio
from collections.abc import Callable
import json
import time
import uuid
from typing import Any


class ClientError(Exception):
    pass


class ConnectionFailure(ClientError):
    pass


class CommandRejected(ClientError):
    def __init__(self, response: dict[str, Any]) -> None:
        self.response = response
        super().__init__(
            f"{response.get('code', 'rejected')}: "
            f"{response.get('message', '')}"
        )


def websocket_url(host: str, path: str) -> str:
    base = host.rstrip("/")
    if base.startswith("http://"):
        base = "ws://" + base[len("http://") :]
    elif base.startswith("https://"):
        base = "wss://" + base[len("https://") :]
    elif not base.startswith(("ws://", "wss://")):
        base = "ws://" + base
    return base + path


def make_request(
    command: str,
    arguments: dict[str, Any] | None = None,
    *,
    request_id: str | None = None,
    client_id: str = "lupa-experiment",
) -> tuple[str, dict[str, Any]]:
    request = {
        "api_version": 1,
        "request_id": request_id or str(uuid.uuid4()),
        "client_id": client_id,
        "command": command,
        "arguments": arguments or {},
    }
    return (
        json.dumps(request, separators=(",", ":"), sort_keys=True),
        request,
    )


def reconcile_capture(
    expected_boot_id: str,
    expected_run_id: str,
    status_response: dict[str, Any],
) -> str:
    if status_response.get("boot_id") != expected_boot_id:
        return "rebooted"
    capture = status_response.get("result", {}).get("capture", {})
    if capture.get("run_id") != expected_run_id:
        return "lost"
    phase = capture.get("phase")
    if phase in {"active", "stopping"}:
        return "active"
    if phase == "completed":
        return "completed"
    return "lost"


class ApiClient:
    def __init__(
        self,
        host: str,
        *,
        timeout: float = 2.0,
        retries: int = 2,
        logger: Callable[[dict[str, Any]], None] | None = None,
    ) -> None:
        self.host = host
        self.timeout = timeout
        self.retries = retries
        self.logger = logger
        self.websocket: Any = None
        self.events: list[dict[str, Any]] = []

    async def __aenter__(self) -> "ApiClient":
        await self._connect()
        return self

    async def _connect(self) -> None:
        try:
            import websockets

            self.websocket = await websockets.connect(
                websocket_url(self.host, "/api/v1/control"),
                open_timeout=5,
                close_timeout=2,
                ping_interval=20,
                max_size=4096,
            )
        except Exception as error:
            raise ConnectionFailure(str(error)) from error

    async def _reconnect(self) -> None:
        if self.websocket is not None:
            try:
                await self.websocket.close()
            except Exception:
                pass
        self.websocket = None
        await self._connect()

    async def __aexit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        if self.websocket is not None:
            await self.websocket.close()
            self.websocket = None

    def _log(self, entry: dict[str, Any]) -> None:
        if self.logger is not None:
            self.logger(entry)

    async def command(
        self,
        command: str,
        arguments: dict[str, Any] | None = None,
        *,
        request_id: str | None = None,
        allow_rejected: bool = False,
    ) -> dict[str, Any]:
        if self.websocket is None:
            raise ConnectionFailure("control WebSocket is not connected")

        encoded, request = make_request(
            command,
            arguments,
            request_id=request_id,
        )
        self._log(
            {
                "direction": "request",
                "host_monotonic_ns": time.perf_counter_ns(),
                "payload": request,
            }
        )

        for attempt in range(self.retries + 1):
            try:
                await self.websocket.send(encoded)
                while True:
                    message = await asyncio.wait_for(
                        self.websocket.recv(),
                        timeout=self.timeout,
                    )
                    if not isinstance(message, str):
                        raise ConnectionFailure(
                            "binary frame received on control channel"
                        )
                    response = json.loads(message)
                    if response.get("request_id") != request["request_id"]:
                        self.events.append(response)
                        self._log(
                            {
                                "direction": "event",
                                "host_monotonic_ns": time.perf_counter_ns(),
                                "payload": response,
                            }
                        )
                        continue
                    self._log(
                        {
                            "direction": "response",
                            "host_monotonic_ns": time.perf_counter_ns(),
                            "payload": response,
                        }
                    )
                    if not response.get("accepted", False) and not allow_rejected:
                        raise CommandRejected(response)
                    return response
            except asyncio.TimeoutError:
                if attempt >= self.retries:
                    raise ConnectionFailure(
                        f"no acknowledgement for {command}"
                    ) from None
                # Resend the byte-identical request ID and content.
                continue
            except CommandRejected:
                raise
            except Exception as error:
                if attempt >= self.retries:
                    raise ConnectionFailure(str(error)) from error
                await self._reconnect()
                continue

        raise ConnectionFailure(f"no acknowledgement for {command}")

    async def read_binary(self) -> bytes:
        """Read the next WebSocket message expecting BINARY (e.g. the blob that follows a
        shot.snapshot ack). Skips any interleaved JSON event messages."""
        if self.websocket is None:
            raise ConnectionFailure("control WebSocket is not connected")
        while True:
            message = await asyncio.wait_for(
                self.websocket.recv(), timeout=self.timeout
            )
            if isinstance(message, (bytes, bytearray)):
                return bytes(message)
            # JSON event arrived before the binary payload; record and keep waiting.
            try:
                self.events.append(json.loads(message))
            except Exception:
                pass

    async def clock_ping(self, count: int = 3) -> list[dict[str, Any]]:
        samples: list[dict[str, Any]] = []
        for _ in range(count):
            host_send_ns = time.perf_counter_ns()
            response = await self.command(
                "clock.ping",
                {"host_monotonic_ns": host_send_ns},
            )
            host_receive_ns = time.perf_counter_ns()
            result = response["result"]
            firmware_midpoint_ns = (
                int(result["firmware_receive_us"])
                + int(result["firmware_send_us"])
            ) * 500
            host_midpoint_ns = (host_send_ns + host_receive_ns) // 2
            samples.append(
                {
                    "host_send_ns": host_send_ns,
                    "host_receive_ns": host_receive_ns,
                    "round_trip_ns": host_receive_ns - host_send_ns,
                    "firmware_host_offset_ns": (
                        firmware_midpoint_ns - host_midpoint_ns
                    ),
                    "uncertainty_ns": (host_receive_ns - host_send_ns) // 2,
                }
            )
        return sorted(samples, key=lambda item: item["round_trip_ns"])
