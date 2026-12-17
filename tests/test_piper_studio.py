"""
Tests for AgileX Piper (CAN) + 7-DOF Feetech Leader integration in SO101-Studio.
Covers STS3215 bit-15 decoding, calibration normalization, mapping bounds, virtual devices,
E-stop safety, server routes, and LAN view-only enforcement.
"""

import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import server
from hardware.piper_can import list_can_ports
from hardware.piper_controller import (
    PIPER_MAX_STEP_RAD,
    PiperTeleopManager,
    SIM_LEADER_7DOF_PORT,
    SIM_PIPER_PORT,
    decode_sts_sign_magnitude,
    map_leader7dof_to_piper,
    normalize_7dof_tick,
)
from test_lan_view_only import LAN_PEER, LOCAL_PAGE, first_telemetry, run_client


@pytest.fixture(autouse=True)
def isolated_piper_mgr(tmp_path, monkeypatch):
    mgr = PiperTeleopManager(calib_path=str(tmp_path / "piper_leader_calibration.json"))
    monkeypatch.setattr(server, "piper_mgr", mgr)
    monkeypatch.setattr(server, "active_profile", "so101")
    return mgr


def test_decode_sts_sign_magnitude_handles_zero_crossing():
    assert decode_sts_sign_magnitude(0) == 0
    assert decode_sts_sign_magnitude(2048) == 2048
    assert decode_sts_sign_magnitude(34359) == -1591


def test_normalize_and_map_leader7dof_bounds():
    entry_joint = {"norm": "m100_100", "range_min": 800, "range_max": 3200}
    assert normalize_7dof_tick(800, entry_joint) == pytest.approx(-100.0)
    assert normalize_7dof_tick(2000, entry_joint) == pytest.approx(0.0)
    assert normalize_7dof_tick(3200, entry_joint) == pytest.approx(100.0)

    entry_grip = {"norm": "0_100", "range_min": -1591, "range_max": 271}
    assert normalize_7dof_tick(-1591, entry_grip) == pytest.approx(0.0)
    assert normalize_7dof_tick(271, entry_grip) == pytest.approx(100.0)

    mapped_low = map_leader7dof_to_piper({
        "shoulder_pan.pos": -100,
        "shoulder_lift.pos": -100,
        "elbow_flex.pos": -100,
        "elbow_roll.pos": -100,
        "wrist_flex.pos": -100,
        "wrist_roll.pos": -100,
        "gripper.pos": 0,
    })
    assert mapped_low["joint1"] == pytest.approx(2.2)
    assert mapped_low["joint2"] == pytest.approx(0.0)
    assert mapped_low["joint3"] == pytest.approx(-2.9)
    assert mapped_low["gripper"] == pytest.approx(0.0)

    mapped_high = map_leader7dof_to_piper({
        "shoulder_pan.pos": 100,
        "shoulder_lift.pos": 100,
        "elbow_flex.pos": 100,
        "elbow_roll.pos": 100,
        "wrist_flex.pos": 100,
        "wrist_roll.pos": 100,
        "gripper.pos": 100,
    })
    assert mapped_high["joint1"] == pytest.approx(-2.2)
    assert mapped_high["joint2"] == pytest.approx(3.1)
    assert mapped_high["joint6"] == pytest.approx(-1.5)
    assert mapped_high["gripper"] == pytest.approx(0.08)


def test_list_can_ports_safe_without_hardware():
    ports = list_can_ports()
    assert isinstance(ports, list)


def test_virtual_piper_calibration_and_teleop(isolated_piper_mgr):
    mgr = isolated_piper_mgr
    ok_l, _ = mgr.leader.connect(SIM_LEADER_7DOF_PORT, mock=True)
    ok_f, _ = mgr.follower.connect(SIM_PIPER_PORT, mock=True)
    assert ok_l and ok_f
    assert not mgr.follower.enabled

    # Align leader ticks so J1-J6 map within 18 deg of Piper's 0 pose
    # J1=0 -> 2048, J2=0 -> 800, J3=0 -> 3296, J4=0 -> 2048, J5=0 -> 2048, J6~0 -> ~2226
    mgr.leader.set_mock_positions({1: 2048, 2: 800, 3: 3296, 4: 2048, 5: 2048, 6: 2226, 7: 0})
    r = mgr.readiness()
    assert r["ready"] is True

    ok_t, _ = mgr.start_teleop(alpha=0.25, speed_pct=40)
    assert ok_t and mgr.is_mirroring and mgr.follower.enabled

    # Step manual goal safety & E-STOP latch
    mgr.emergency_stop()
    assert mgr.estopped is True
    assert mgr.is_mirroring is False
    assert mgr.follower.enabled is False

    # Calibration sweep & save
    mgr.reset_emergency_stop()
    mgr.capture_leader_neutral()
    mgr.start_leader_sweep()
    mgr.leader.set_mock_positions({1: 900})
    mgr.step()
    mgr.leader.set_mock_positions({1: 3100})
    mgr.step()
    mgr.stop_leader_sweep()
    saved = mgr.save_leader_calibration()
    assert saved["success"] is True
    with open(mgr.leader.calib_path) as f:
        data = json.load(f)
    assert data["joints"]["shoulder_pan"]["range_min"] == 900
    assert data["joints"]["shoulder_pan"]["range_max"] == 3100


def test_manual_goal_stepping_and_estop(isolated_piper_mgr):
    f = isolated_piper_mgr.follower
    f.connect(SIM_PIPER_PORT, mock=True)
    f.enable_can_control(30)
    f.set_manual_goal(1, 90.0)
    f.step_manual_goals()
    assert abs(f.target_rad[1]) <= PIPER_MAX_STEP_RAD + 1e-6

    isolated_piper_mgr.emergency_stop()
    assert f.manual_goals == {}
    assert f.enabled is False


def test_server_profile_piper_routes_and_lan_security(isolated_piper_mgr):
    async def local_scenario(client):
        ports = await (await client.get("/api/ports")).json()
        assert "can_ports" in ports

        r_prof = await client.post("/api/profile", json={"profile": "piper_7dof"}, headers=LOCAL_PAGE)
        assert r_prof.status == 200
        assert (await r_prof.json())["profile"] == "piper_7dof"

        r_bad = await client.post("/api/profile", json={"profile": "invalid"}, headers=LOCAL_PAGE)
        assert r_bad.status == 400

        await client.post("/api/piper/connect", json={"arm": "leader", "port": SIM_LEADER_7DOF_PORT}, headers=LOCAL_PAGE)
        await client.post("/api/piper/connect", json={"arm": "follower", "port": SIM_PIPER_PORT}, headers=LOCAL_PAGE)

        # Zero calibration without confirm=True must be rejected
        r_zero_unconfirmed = await client.post("/api/piper/zero", json={"joints": [1], "confirm": False}, headers=LOCAL_PAGE)
        assert r_zero_unconfirmed.status == 400
        r_zero_ok = await client.post("/api/piper/zero", json={"joints": [1, 2], "confirm": True}, headers=LOCAL_PAGE)
        assert r_zero_ok.status == 200 and (await r_zero_ok.json())["success"] is True

        async with client.ws_connect("/ws/telemetry", headers=LOCAL_PAGE) as ws:
            tel = await first_telemetry(ws)
            assert tel["profile"] == "piper_7dof"
            assert "piper" in tel and tel["piper"]["follower"]["connected"] is True

    run_client("127.0.0.1", local_scenario)

    async def lan_scenario(client):
        for url, payload in [
            ("/api/profile", {"profile": "piper_7dof"}),
            ("/api/piper/connect", {"arm": "follower", "port": SIM_PIPER_PORT}),
            ("/api/piper/mode", {"action": "enable"}),
            ("/api/piper/zero", {"joints": [1], "confirm": True}),
            ("/api/piper/teleop", {"enable": True}),
        ]:
            res = await client.post(url, json=payload, headers=LOCAL_PAGE)
            assert res.status == 403, f"LAN peer must be forbidden on {url}"

    run_client(LAN_PEER, lan_scenario)


# ---------------------------------------------------------------- safety fixes
from types import SimpleNamespace  # noqa: E402

from hardware.piper_controller import PiperArmDevice  # noqa: E402


class FakePiperSDK:
    """C_PiperInterface_V2 stand-in: reports a pose, records the joint commands it is sent."""

    def __init__(self, mdeg, hz=200.0):
        self.mdeg, self.hz, self.sent = mdeg, hz, []

    def GetArmJointMsgs(self):
        js = SimpleNamespace(**{f"joint_{i}": v for i, v in enumerate(self.mdeg, start=1)})
        return SimpleNamespace(joint_state=js, Hz=self.hz)

    def GetArmGripperMsgs(self):
        return SimpleNamespace(gripper_state=SimpleNamespace(grippers_angle=20_000, grippers_effort=0))

    def GetArmStatus(self):
        return SimpleNamespace(arm_status=SimpleNamespace(ctrl_mode=1, arm_status=0, err_code=0))

    def JointCtrl(self, *mdegs):
        self.sent.append(mdegs)

    def EnableArm(self, **_):
        pass

    def MotionCtrl_2(self, **_):
        pass

    def GripperCtrl(self, **_):
        pass


def real_piper(sdk):
    arm = PiperArmDevice()
    arm.piper, arm.is_connected, arm.is_mock = sdk, True, False
    return arm


def test_nudging_one_joint_leaves_the_others_where_they_are():
    # Shoulder raised, elbow bent: a 5 degree nudge on J1 used to command J2..J6 to zero.
    pose = [0, 69_000, -57_000, 3_000, -20_000, 14_000]
    sdk = FakePiperSDK(pose)
    arm = real_piper(sdk)
    ok, msg = arm.enable_can_control(30)
    assert ok, msg
    arm.set_manual_goal(1, 5.0)
    arm.step_manual_goals()
    first = sdk.sent[0]
    assert all(abs(sent - held) <= 5 for sent, held in zip(first[1:], pose[1:]))   # mdeg, radian round trip
    assert 0 < first[0] <= 5_000


def test_enable_is_refused_without_live_piper_feedback():
    arm = real_piper(FakePiperSDK([0] * 6, hz=0.0))
    ok, msg = arm.enable_can_control(30)
    assert not ok and "feedback" in msg
    assert not arm.enabled


def test_telemetry_does_no_bus_io(isolated_piper_mgr, monkeypatch):
    mgr = isolated_piper_mgr
    mgr.leader.connect(SIM_LEADER_7DOF_PORT, mock=True)
    mgr.follower.connect(SIM_PIPER_PORT, mock=True)
    mgr.step()
    calls = {"leader": 0, "follower": 0}

    def count(name, fn):
        def wrapped(*a, **k):
            calls[name] += 1
            return fn(*a, **k)
        return wrapped

    monkeypatch.setattr(mgr.leader, "read_positions", count("leader", mgr.leader.read_positions))
    monkeypatch.setattr(mgr.follower, "read_state", count("follower", mgr.follower.read_state))
    data = mgr.telemetry()
    assert calls == {"leader": 0, "follower": 0}
    assert "can_ports" not in data
    assert set(data["leader"]["normalized"]) == {"shoulder_pan", "shoulder_lift", "elbow_flex", "elbow_roll",
                                                  "wrist_flex", "wrist_roll", "gripper"}


def test_estop_button_answers_and_latches_the_piper(isolated_piper_mgr):
    async def scenario(client):
        res = await client.post("/api/estop", headers=LOCAL_PAGE)
        assert res.status == 200
        body = await res.json()
        assert body["estopped"] and body["released"]["piper"] == {"piper": True}
        assert isolated_piper_mgr.estopped
        await client.post("/api/estop/reset", headers=LOCAL_PAGE)
    run_client("127.0.0.1", scenario)
