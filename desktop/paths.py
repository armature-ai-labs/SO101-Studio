"""Where the app's bundled files are, and where it may write."""

import os
import sys
from pathlib import Path

from platformdirs import user_data_dir

from desktop import APP_AUTHOR, APP_NAME


def resource_dir() -> Path:
    """Studio's code and static files: the PyInstaller bundle when frozen, else the repository."""
    if getattr(sys, "frozen", False):
        return Path(getattr(sys, "_MEIPASS", Path(sys.executable).parent))
    return Path(__file__).resolve().parent.parent


def data_dir() -> Path:
    """Per-user, writable: calibration, arm assignment, settings, the webview's storage.
    macOS ~/Library/Application Support/SO101 Studio, Windows %LOCALAPPDATA%\\Armature AI Labs\\SO101 Studio,
    Linux ~/.local/share/SO101 Studio. SO101_DATA_DIR overrides it (tests, portable installs)."""
    override = os.environ.get("SO101_DATA_DIR")
    path = Path(override) if override else Path(user_data_dir(APP_NAME, APP_AUTHOR))
    path.mkdir(parents=True, exist_ok=True)
    return path


def config_dir() -> Path:
    path = data_dir() / "config"
    path.mkdir(parents=True, exist_ok=True)
    return path


def icon_path() -> Path:
    return resource_dir() / "desktop" / "icons" / "icon-512.png"
