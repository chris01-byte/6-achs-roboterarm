"""Plattformgerechte Ressourcen- und Benutzerdatenpfade der Bench-App."""

from __future__ import annotations

import os
import shutil
import sys
from pathlib import Path


APP_DISPLAY_NAME = "Roboterarm Bench"
APP_SLUG = "roboterarm-bench"
CONFIG_FILENAME = "robot_config.yaml"


def is_frozen() -> bool:
    """Gibt ``True`` für eine von PyInstaller gestartete Anwendung zurück."""
    return bool(getattr(sys, "frozen", False) and hasattr(sys, "_MEIPASS"))


def resource_path(filename: str) -> Path:
    """Löst eine mitgelieferte Ressource in Quellcode und App-Bundle auf."""
    base = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
    return base / filename


def _home_override() -> Path | None:
    value = os.environ.get("ROBOTERARM_BENCH_HOME")
    return Path(value).expanduser() if value else None


def user_config_dir(*, create: bool = False) -> Path:
    """Beschreibbarer Ordner für die editierbare Hardwarekonfiguration."""
    override = _home_override()
    if override is not None:
        path = override / "config"
    elif sys.platform == "win32":
        root = os.environ.get("APPDATA") or os.environ.get("LOCALAPPDATA")
        path = Path(root) / APP_DISPLAY_NAME if root else Path.home() / APP_DISPLAY_NAME
    elif sys.platform == "darwin":
        path = Path.home() / "Library" / "Application Support" / APP_DISPLAY_NAME
    else:
        root = os.environ.get("XDG_CONFIG_HOME")
        path = Path(root) / APP_SLUG if root else Path.home() / ".config" / APP_SLUG
    if create:
        path.mkdir(parents=True, exist_ok=True)
    return path


def user_state_dir(*, create: bool = False) -> Path:
    """Beschreibbarer Ordner für Laufzeitdaten und Protokolle."""
    override = _home_override()
    if override is not None:
        path = override / "state"
    elif sys.platform == "win32":
        root = os.environ.get("LOCALAPPDATA") or os.environ.get("APPDATA")
        path = Path(root) / APP_DISPLAY_NAME if root else Path.home() / APP_DISPLAY_NAME
    elif sys.platform == "darwin":
        path = Path.home() / "Library" / "Logs" / APP_DISPLAY_NAME
    else:
        root = os.environ.get("XDG_STATE_HOME")
        path = Path(root) / APP_SLUG if root else Path.home() / ".local" / "state" / APP_SLUG
    if create:
        path.mkdir(parents=True, exist_ok=True)
    return path


def log_dir(*, create: bool = True) -> Path:
    """Liefert den dauerhaft beschreibbaren Protokollordner."""
    path = user_state_dir(create=create) / "logs"
    if create:
        path.mkdir(parents=True, exist_ok=True)
    return path


def active_config_path() -> Path:
    """Liefert die aktive YAML-Datei und legt sie bei App-Starts initial an."""
    explicit = os.environ.get("ROBOTERARM_BENCH_CONFIG")
    if explicit:
        return Path(explicit).expanduser().resolve()

    bundled = resource_path(CONFIG_FILENAME)
    if not is_frozen():
        return bundled

    writable = user_config_dir(create=True) / CONFIG_FILENAME
    if not writable.exists():
        shutil.copyfile(bundled, writable)
    return writable
