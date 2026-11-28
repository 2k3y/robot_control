"""Shared storage for calibration values in calibration.json.

File format (each feature owns one top-level section and never touches others):

    {
      "version": 1,
      "servo":   {"center_offset_deg": 0.0},
      "drive":   {"left_trim": 1.0, "right_trim": 1.0},
      "battery": {"divider_ratio": 3.0}
    }

Callers pass their own defaults (taken from config.py), so this module does not
need to know which keys exist.
"""

from __future__ import annotations

import json
import logging
import math
import os
import threading
from pathlib import Path
from typing import Any

LOG = logging.getLogger(__name__)

CALIBRATION_PATH = Path(__file__).with_name("calibration.json")
FORMAT_VERSION = 1

_lock = threading.Lock()


def _read_all(path: Path) -> dict[str, Any]:
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return {}
    except (OSError, UnicodeDecodeError) as exc:
        LOG.warning("Cannot read %s (%s), using defaults", path, exc)
        return {}
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        LOG.warning("%s is not valid JSON, using defaults", path)
        return {}
    if not isinstance(data, dict):
        LOG.warning("%s does not contain a JSON object, using defaults", path)
        return {}
    return data


def load_section(
    name: str, defaults: dict[str, float], path: Path = CALIBRATION_PATH
) -> dict[str, float]:
    """Return defaults overridden by numeric values stored in section ``name``."""
    with _lock:
        section = _read_all(path).get(name)
    result = dict(defaults)
    if not isinstance(section, dict):
        return result
    for key in defaults:
        value = section.get(key)
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
        ):
            if key in section:
                LOG.warning(
                    "Ignoring non-finite or non-numeric %s.%s in %s", name, key, path
                )
            continue
        result[key] = float(value)
    return result


def save_section(
    name: str, values: dict[str, float], path: Path = CALIBRATION_PATH
) -> None:
    """Replace section ``name`` atomically, keeping all other sections."""
    with _lock:
        data = _read_all(path)
        data["version"] = FORMAT_VERSION
        data[name] = {key: float(value) for key, value in values.items()}
        tmp = path.with_name(path.name + ".tmp")
        # fsync before the rename: the robot runs on a battery and may lose power.
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(data, indent=2, sort_keys=True) + "\n")
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
