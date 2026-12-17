"""
/api/desktop/*: what the start window, fix-it screen and settings window ask the app for.

Mounted only by the desktop app, behind server.py's local_origin_only middleware like every Studio route:
a LAN viewer (when allowed at all) can read these, never change them.
"""

import asyncio
import os
import platform
import subprocess
import sys

from aiohttp import web

import server
from desktop import __version__, hardware
from hardware.piper_controller import SIM_LEADER_7DOF_PORT, SIM_PIPER_PORT

STUDIO_PROFILE = {"so101": "so101", "piper_7dof": "piper_7dof", "simulation": "so101"}


def _connect_simulated(profile):
    """Virtual arms for the chosen setup. Connecting a simulated arm touches no hardware."""
    if profile == "piper_7dof":
        server.piper_mgr.leader.connect(SIM_LEADER_7DOF_PORT, mock=True)
        server.piper_mgr.follower.connect(SIM_PIPER_PORT, mock=True)
        return
    pair = server.pair_named("A")
    for role in ("leader", "follower"):
        arm = server.arm_of(pair, role)
        if not arm.is_connected:
            arm.connect("MOCK", baudrate=1000000, mock=True)


class DesktopRoutes:
    def __init__(self, settings, config_dir, data_dir, shell):
        """shell: open_window(name) and lan_url() from desktop.app (the native side)."""
        self.settings, self.config_dir, self.data_dir, self.shell = settings, str(config_dir), str(data_dir), shell

    def mount(self, app):
        app.router.add_get("/api/desktop/info", self.info)
        app.router.add_get("/api/desktop/hardware", self.hardware)
        app.router.add_post("/api/desktop/settings", self.update_settings)
        app.router.add_post("/api/desktop/open", self.open_setup)
        app.router.add_post("/api/desktop/fix", self.fix)
        app.router.add_post("/api/desktop/window", self.window)
        app.router.add_post("/api/desktop/reveal", self.reveal)

    async def info(self, request):
        local = server.may_control(request)
        return web.json_response({
            "success": True, "desktop": True, "version": __version__, "platform": platform.system(),
            "settings": self.settings.public(), "control": local,
            "data_dir": self.data_dir if local else None, "lan_url": self.shell.lan_url(),
        })

    async def hardware(self, request):
        profile = request.query.get("profile", self.settings.get("last_profile"))
        if profile not in STUDIO_PROFILE:
            return web.json_response({"success": False, "message": f"Unknown setup {profile!r}."}, status=400)
        checks = await asyncio.to_thread(hardware.check, profile, self.config_dir)
        return web.json_response({"success": True, "profile": profile, "checks": checks})

    async def update_settings(self, request):
        data = await server.json_body(request)
        refused = self.settings.update(data.get("changes", {}))
        return web.json_response({"success": not refused, "settings": self.settings.public(), "refused": refused})

    async def open_setup(self, request):
        data = await server.json_body(request)
        profile = data.get("profile")
        if profile not in STUDIO_PROFILE:
            return web.json_response({"success": False, "message": f"Unknown setup {profile!r}."}, status=400)
        if server.any_estopped():
            return web.json_response({"success": False, "message": "E-STOP is latched: reset it in Studio first."}, status=409)
        self.settings.update({"last_profile": profile, "open_last_profile": bool(data.get("remember"))})
        server.active_profile = STUDIO_PROFILE[profile]
        if data.get("simulate") or profile == "simulation":
            await asyncio.to_thread(_connect_simulated, profile)
        return web.json_response({"success": True, "url": "/", "profile": server.active_profile})

    async def fix(self, request):
        data = await server.json_body(request)
        if data.get("kind") != "can_up":
            return web.json_response({"success": False, "message": "Studio can only run the CAN fix itself."}, status=400)
        ok, msg = await asyncio.to_thread(hardware.bring_can_up, str(data.get("iface", "can0")))
        return web.json_response({"success": ok, "message": msg})

    async def window(self, request):
        data = await server.json_body(request)
        name = data.get("name")
        if name not in ("settings", "start"):
            return web.json_response({"success": False, "message": f"Unknown window {name!r}."}, status=400)
        self.shell.open_window(name)
        return web.json_response({"success": True})

    async def reveal(self, request):
        path = self.data_dir
        if sys.platform == "darwin":
            cmd = ["open", path]
        elif sys.platform == "win32":
            os.startfile(path)   # noqa: S606 (opens the user's own data folder in Explorer)
            return web.json_response({"success": True})
        else:
            cmd = ["xdg-open", path]
        try:
            subprocess.Popen(cmd)
        except OSError as e:
            return web.json_response({"success": False, "message": str(e)})
        return web.json_response({"success": True})
