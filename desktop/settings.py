"""The desktop app's settings: one JSON file in the data folder, every value checked on the way in."""

import json
import os
import threading

PROFILES = ("so101", "piper_7dof", "simulation")

DEFAULTS = {
    "last_profile": "piper_7dof",
    "open_last_profile": False,     # skip the start window and open last_profile straight away
    "esc_estop": True,              # Esc in a Studio window presses E-STOP (unless a dialog is open)
    "keep_awake": True,             # no system sleep while an arm is connected
    "allow_lan_viewers": False,     # bind 0.0.0.0 on the next launch; other computers can only watch
    "lan_port": 8080,               # fixed port for LAN viewers (local-only uses a free port)
}

# Rules that are part of how Studio keeps people safe: shown in Settings, never changeable.
LOCKED = {"stop_mirroring_on_close": True}

_lock = threading.Lock()


def _valid(key, value):
    if key == "last_profile":
        return value in PROFILES
    if key == "lan_port":
        return isinstance(value, int) and not isinstance(value, bool) and 1024 <= value <= 65535
    return isinstance(value, bool)


class Settings:
    def __init__(self, path):
        self.path = str(path)
        self.values = dict(DEFAULTS)
        try:
            with open(self.path) as f:
                stored = json.load(f)
            self.values.update({k: v for k, v in stored.items() if k in DEFAULTS and _valid(k, v)})
        except (OSError, ValueError, AttributeError):
            pass

    def get(self, key):
        return self.values[key]

    def public(self):
        return {**self.values, **LOCKED}

    def update(self, changes):
        """Applies the valid changes; returns {key: why} for the ones refused."""
        refused = {}
        with _lock:
            for key, value in changes.items():
                if key in LOCKED:
                    refused[key] = "This one stays on: it is part of how Studio keeps people safe."
                elif key not in DEFAULTS:
                    refused[key] = "Unknown setting."
                elif not _valid(key, value):
                    refused[key] = "Not a valid value."
                else:
                    self.values[key] = value
            self._save()
        return refused

    def _save(self):
        tmp = self.path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.values, f, indent=2)
        os.replace(tmp, self.path)
