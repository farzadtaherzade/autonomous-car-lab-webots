"""Read configuration from the project .env file without extra dependencies.

Every tunable value lives in ``.env`` (see ``.env.example``). Real environment
variables take precedence, so Webots and CI can override a value without
editing the file. The loader resolves paths from this file's location, which
means it works both from the project root and from the Webots controller
working directory.

This module deliberately has no third-party imports: the Webots controller
imports it before OpenCV, numpy or ultralytics.
"""

from __future__ import annotations

import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CONFIG_PATH = ROOT / ".env"

_CACHE: dict[str, str] | None = None


def load(path: Path | None = None) -> dict[str, str]:
    """Parse KEY=VALUE lines once; environment variables win over the file."""
    global _CACHE
    if _CACHE is not None and path is None:
        return _CACHE
    target = Path(path) if path is not None else CONFIG_PATH
    values: dict[str, str] = {}
    if target.is_file():
        for raw in target.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            value = value.strip()
            if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
                value = value[1:-1]
            values[key.strip()] = value
    values.update({k: v for k, v in os.environ.items() if k in values or k.startswith((
        "CAM_", "VEH_", "BEV_", "SEG_", "FIT_", "CTRL_", "YOLO_", "LOG_", "REPORT_",
        "TIMESTEP_", "SIM_", "GATE_", "DATA_", "TRAIN_", "VERIFY_", "WORLD_", "PATH_",
        "VIEW_", "HUD_"))})
    if path is None:
        _CACHE = values
    return values


def _raw(key: str, default) -> str:
    return load().get(key, str(default))


def get_str(key: str, default: str) -> str:
    """Return a string value; missing keys use ``default``."""
    return _raw(key, default)


def get_int(key: str, default: int) -> int:
    """Return an integer value; malformed values fall back to ``default``."""
    try:
        return int(float(_raw(key, default)))
    except (TypeError, ValueError):
        return default


def get_float(key: str, default: float) -> float:
    """Return a float value; malformed values fall back to ``default``."""
    try:
        return float(_raw(key, default))
    except (TypeError, ValueError):
        return default


def get_bool(key: str, default: bool) -> bool:
    """Return a boolean; accepts 1/0, true/false, yes/no (case-insensitive)."""
    value = _raw(key, int(default)).strip().lower()
    return value in ("1", "true", "yes", "on")


def get_tuple(key: str, default) -> tuple[float, ...]:
    """Return a comma-separated tuple of floats, e.g. ``0.15,0.10,0.0``.

    When the key is missing we serialise ``default`` into the same text form so
    an older .env still yields the default values instead of an empty tuple.
    """
    fallback = ",".join(str(float(value)) for value in default)
    try:
        return tuple(float(part.strip()) for part in _raw(key, fallback).split(",")
                     if part.strip())
    except ValueError:
        return tuple(default)


def get_path(key: str, default) -> Path:
    """Return a Path, resolving relative entries against the project root."""
    value = Path(_raw(key, default)).expanduser()
    return value if value.is_absolute() else ROOT / value
