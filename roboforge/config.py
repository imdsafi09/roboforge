"""Per-user settings file (currently just an optional Claude API key).

Windows: %APPDATA%\\RoboForge\\config.json    Linux/macOS: ~/.config/roboforge/config.json
Shortcut-launched apps often do not inherit shell environment variables, so `roboforge set-key`
stores the key here. ANTHROPIC_API_KEY (or an `ant auth login` profile) still wins when present.
"""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path


def config_dir() -> Path:
    if sys.platform == "win32":
        return Path(os.environ.get("APPDATA") or Path.home() / "AppData" / "Roaming") / "RoboForge"
    return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "roboforge"


def config_path() -> Path:
    return config_dir() / "config.json"


def load() -> dict:
    try:
        return json.loads(config_path().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def save(cfg: dict) -> Path:
    p = config_path()
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_suffix(".tmp")
    tmp.write_text(json.dumps(cfg, indent=2), encoding="utf-8")
    if sys.platform != "win32":
        os.chmod(tmp, 0o600)
    os.replace(tmp, p)
    return p


def client_kwargs() -> dict:
    """Extra arguments for anthropic.Anthropic(): the stored key, only when nothing else is configured."""
    if os.environ.get("ANTHROPIC_API_KEY") or os.environ.get("ANTHROPIC_AUTH_TOKEN"):
        return {}
    key = load().get("anthropic_api_key")
    return {"api_key": key} if key else {}
