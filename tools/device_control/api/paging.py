"""Shared paged binary pull primitive."""

from __future__ import annotations

from typing import Any

from .client import ApiClient, ConnectionFailure


async def pull_binary(
    client: ApiClient,
    *,
    pull_command: str,
    total_length: int,
    max_pages: int = 512,
) -> bytes:
    payload = bytearray()
    for _ in range(max_pages):
        if len(payload) >= total_length:
            break
        acknowledgement = await client.command(
            pull_command,
            {"offset": len(payload)},
        )
        result: dict[str, Any] = acknowledgement.get("result", {})
        chunk_length = int(result.get("chunk_len", 0))
        if chunk_length == 0:
            break
        chunk = await client.read_binary()
        if len(chunk) != chunk_length:
            raise ConnectionFailure(
                f"paged pull mismatch: ack {chunk_length}, received {len(chunk)}"
            )
        payload.extend(chunk)
    else:
        raise ConnectionFailure("paged pull exceeded expected page count")
    if len(payload) != total_length:
        raise ConnectionFailure(
            f"paged pull length mismatch: expected {total_length}, received {len(payload)}"
        )
    return bytes(payload)


async def pull_binary_pages(
    client: ApiClient,
    *,
    status_command: str,
    status_result_key: str,
    pull_command: str,
    length_field: str = "length",
    chunk_length_field: str = "chunk_len",
    max_pages: int = 512,
) -> bytes:
    status = await client.command(status_command)
    result = status.get("result", {})
    total = int(result.get(status_result_key, result.get(length_field, 0)))
    payload = bytearray()
    for _ in range(max_pages):
        if len(payload) >= total:
            break
        acknowledgement = await client.command(
            pull_command,
            {"offset": len(payload)},
        )
        pull_result: dict[str, Any] = acknowledgement.get("result", {})
        chunk_length = int(pull_result.get(chunk_length_field, 0))
        if chunk_length == 0:
            break
        chunk = await client.read_binary()
        if len(chunk) != chunk_length:
            raise ConnectionFailure(
                f"paged pull mismatch: ack {chunk_length}, received {len(chunk)}"
            )
        payload.extend(chunk)
    else:
        raise ConnectionFailure("paged pull exceeded expected page count")
    if len(payload) != total:
        raise ConnectionFailure(
            f"paged pull length mismatch: expected {total}, received {len(payload)}"
        )
    return bytes(payload)
