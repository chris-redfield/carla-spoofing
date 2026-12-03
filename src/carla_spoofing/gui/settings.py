"""Panel preferences (language, window size, section proportions).

One small JSON file, ~/.config/carla-spoofing/panel.json. Unreadable or missing
files mean defaults; saving never raises.
"""
from __future__ import annotations

import json
import os
from typing import Any, Dict


def config_path() -> str:
    base = os.environ.get("XDG_CONFIG_HOME") or os.path.join(
        os.path.expanduser("~"), ".config")
    return os.path.join(base, "carla-spoofing", "panel.json")


def load() -> Dict[str, Any]:
    try:
        with open(config_path(), encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def update(**values: Any) -> None:
    """Merge ``values`` into the saved preferences (None removes a key)."""
    data = load()
    for key, value in values.items():
        if value is None:
            data.pop(key, None)
        else:
            data[key] = value
    path = config_path()
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f)
    except OSError:
        pass
