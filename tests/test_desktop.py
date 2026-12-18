"""
Risk pinned: the desktop app must open a setup without moving anything, keep its safety rules out of reach of
settings, refuse commands from other computers like the rest of Studio, and leave plain (browser) Studio as it was.
Run: .venv/bin/python -m pytest tests/test_desktop.py   (needs desktop/requirements.txt for platformdirs)
"""

import asyncio
import json
import os
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
pytest.importorskip("platformdirs")

from aiohttp import web  # noqa: E402
from aiohttp.test_utils import TestClient, TestServer  # noqa: E402

import server  # noqa: E402
from desktop import hardware  # noqa: E402
from desktop.routes import DesktopRoutes  # noqa: E402
from desktop.settings import DEFAULTS, Settings  # noqa: E402
from hardware.piper_controller import PiperTeleopManager  # noqa: E402

LOCAL = {"Origin": "http://127.0.0.1:8765"}


class Shell:
    def __init__(self):
        self.opened = []

    def open_window(self, name):
        self.opened.append(name)

    def lan_url(self):
        return None


@pytest.fixture
def desk(tmp_path, monkeypatch):
    monkeypatch.setattr(server, "piper_mgr", PiperTeleopManager(calib_path=str(tmp_path / "piper.json")))
    monkeypatch.setattr(server, "active_profile", "so101")
    for mgr in server.pairs.values():
        mgr.reset_emergency_stop()
    settings = Settings(tmp_path / "settings.json")
    shell = Shell()
    routes = DesktopRoutes(settings, tmp_path, tmp_path, shell)
    return SimpleNamespace(settings=settings, shell=shell, routes=routes, tmp=tmp_path)


def run(routes, scenario, peer="127.0.0.1"):
    app = server.init_app(mount=routes.mount if routes else None)

    @web.middleware
    async def from_peer(request, handler):
        return await handler(request.clone(remote=peer))
    app.middlewares.insert(0, from_peer)

    async def main():
        async with TestClient(TestServer(app)) as client:
            try:
                return await scenario(client)
            finally:
                for mgr in server.pairs.values():
                    for arm in (mgr.leader, mgr.follower):
                        if arm.is_connected:
                            arm.disconnect()
    return asyncio.run(main())


# ---------------------------------------------------------------- settings
def test_settings_keep_safety_rules_locked_and_reject_bad_values(tmp_path):
    s = Settings(tmp_path / "settings.json")
    refused = s.update({"stop_mirroring_on_close": False, "lan_port": 80, "last_profile": "rocket",
                        "keep_awake": "yes", "esc_estop": False, "surprise": 1})
    assert set(refused) == {"stop_mirroring_on_close", "lan_port", "last_profile", "keep_awake", "surprise"}
    assert s.public()["stop_mirroring_on_close"] is True
    assert s.get("esc_estop") is False
    assert json.loads((tmp_path / "settings.json").read_text())["esc_estop"] is False


def test_a_hand_edited_settings_file_cannot_switch_off_safety(tmp_path):
    (tmp_path / "settings.json").write_text(json.dumps({"stop_mirroring_on_close": False, "lan_port": "8080",
                                                        "keep_awake": False}))
    s = Settings(tmp_path / "settings.json")
    assert s.public()["stop_mirroring_on_close"] is True
    assert s.get("lan_port") == DEFAULTS["lan_port"]
    assert s.get("keep_awake") is False


# ---------------------------------------------------------------- hardware check
def test_hardware_check_reports_each_need(monkeypatch, tmp_path):
    board = SimpleNamespace(device="/dev/ttyACM0", vid=0x1A86)
    monkeypatch.setattr(hardware.serial.tools.list_ports, "comports", lambda: [board])
    monkeypatch.setattr(hardware, "socketcan_interfaces", lambda: {"can0": False})
    monkeypatch.setattr(hardware, "serial_permission_check", lambda ports: None)
    checks = {c["id"]: c for c in hardware.check("piper_7dof", str(tmp_path))}
    assert checks["leader"]["status"] == "ok"
    assert checks["can"]["status"] == "fix" and checks["can"]["fix"]["command"].startswith("sudo ip link set can0 up")
    assert checks["leader_calibration"]["status"] == "todo"
    so101 = {c["id"]: c["status"] for c in hardware.check("so101", str(tmp_path))}
    assert so101 == {"boards": "todo", "assignment": "todo", "calibration": "todo"}


# ---------------------------------------------------------------- routes
def test_open_in_simulation_connects_virtual_arms_only(desk):
    async def scenario(client):
        res = await (await client.post("/api/desktop/open", json={"profile": "piper_7dof", "simulate": True}, headers=LOCAL)).json()
        assert res["success"] and server.active_profile == "piper_7dof"
        assert server.piper_mgr.leader.is_mock and server.piper_mgr.follower.is_mock
        assert not server.piper_mgr.follower.enabled          # connecting never enables or moves anything
        res = await (await client.post("/api/desktop/open", json={"profile": "simulation"}, headers=LOCAL)).json()
        assert res["success"] and server.active_profile == "so101"
        pair = server.pair_named("A")
        assert pair.leader.is_mock and pair.follower.is_mock and not pair.is_mirroring
    run(desk.routes, scenario)
    assert desk.settings.get("last_profile") == "simulation"


def test_open_is_refused_while_estop_is_latched(desk):
    async def scenario(client):
        await client.post("/api/estop", headers=LOCAL)
        res = await client.post("/api/desktop/open", json={"profile": "so101"}, headers=LOCAL)
        assert res.status == 409
        await client.post("/api/estop/reset", headers=LOCAL)
    run(desk.routes, scenario)


def test_settings_and_windows_through_the_api(desk):
    async def scenario(client):
        res = await (await client.post("/api/desktop/settings", json={"changes": {"keep_awake": False, "stop_mirroring_on_close": False}}, headers=LOCAL)).json()
        assert not res["success"] and "stop_mirroring_on_close" in res["refused"]
        assert res["settings"]["keep_awake"] is False and res["settings"]["stop_mirroring_on_close"] is True
        assert (await client.post("/api/desktop/window", json={"name": "settings"}, headers=LOCAL)).status == 200
        assert (await client.post("/api/desktop/window", json={"name": "terminal"}, headers=LOCAL)).status == 400
        assert (await client.post("/api/desktop/fix", json={"kind": "rm -rf"}, headers=LOCAL)).status == 400
    run(desk.routes, scenario)
    assert desk.shell.opened == ["settings"]


def test_other_computers_can_read_but_not_change_anything(desk):
    async def scenario(client):
        info = await (await client.get("/api/desktop/info")).json()
        assert info["desktop"] and not info["control"] and info["data_dir"] is None
        for path, body in (("/api/desktop/open", {"profile": "simulation"}), ("/api/desktop/settings", {"changes": {}}),
                           ("/api/desktop/fix", {"kind": "can_up"}), ("/api/desktop/window", {"name": "settings"})):
            assert (await client.post(path, json=body, headers=LOCAL)).status == 403, path
    run(desk.routes, scenario, peer="192.168.1.50")
    assert desk.shell.opened == []


def test_plain_studio_answers_the_desktop_probe_quietly():
    async def scenario(client):
        res = await client.get("/api/desktop/info")
        assert res.status == 200 and (await res.json()) == {"desktop": False}
        assert (await client.post("/api/desktop/open", json={"profile": "so101"}, headers=LOCAL)).status in (403, 404, 405)
    run(None, scenario)


def test_config_dir_follows_the_environment(tmp_path):
    import subprocess
    code = "import hardware.arm_controller as a; print(a.CONFIG_DIR)"
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    out = subprocess.run([sys.executable, "-c", code], cwd=root, capture_output=True, text=True,
                         env={**os.environ, "SO101_CONFIG_DIR": str(tmp_path)}).stdout.strip()
    assert out == str(tmp_path)


def test_smoke_test_leaves_the_users_settings_alone(tmp_path, monkeypatch):
    import subprocess
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    env = {k: v for k, v in os.environ.items() if k != "SO101_DATA_DIR"}
    env["HOME"] = env["XDG_DATA_HOME"] = str(tmp_path)          # where the real data folder would be
    out = subprocess.run([sys.executable, "-m", "desktop", "--smoke-test"], cwd=root, env=env,
                         capture_output=True, text=True, timeout=120)
    assert "SMOKE TEST PASSED" in out.stdout, out.stdout + out.stderr
    assert not list(tmp_path.rglob("settings.json"))
