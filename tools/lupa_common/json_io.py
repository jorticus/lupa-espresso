from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def dump_json(value: Any, *, indent: int | None = None) -> str:
    return json.dumps(value, indent=indent, sort_keys=True)


def write_json_atomic(path: str | Path, value: Any, *, indent: int | None = None) -> None:
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    pending = destination.with_name(destination.name + ".new")
    pending.write_text(dump_json(value, indent=indent) + "\n", encoding="utf-8")
    pending.replace(destination)
