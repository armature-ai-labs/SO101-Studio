"""AgileX Piper (CAN 6-DOF + Gripper) and 7-DOF Feetech STS3215 Leader Controller."""

import copy
import json
import logging
import math
import os
import threading
import time

import serial

from hardware.arm_controller import CONFIG_DIR, READ_MAX_AGE_S, READ_TIMEOUT_S, SOFT_START_S
from hardware.feetech_protocol import (
    ADDR_PRESENT_POSITION,
    ADDR_TORQUE_ENABLE,
    packet_read,
    packet_set_torque,
    parse_response,
)
from hardware.piper_can import connect_piper_bus

log = logging.getLogger("so101.piper")

SIM_PIPER_PORT = "SIM_PIPER"
SIM_LEADER_7DOF_PORT = "SIM_LEADER_7DOF"
LEADER_7DOF_CALIB_PATH = os.path.join(CONFIG_DIR, "piper_leader_calibration.json")

PIPER_JOINTS = (
    {"id": 1, "name": "Joint 1 (Base)", "min_rad": -2.6179, "max_rad": 2.6179, "teleop_min": -2.2, "teleop_max": 2.2},
    {"id": 2, "name": "Joint 2 (Shoulder)", "min_rad": 0.0, "max_rad": 3.14, "teleop_min": 0.0, "teleop_max": 3.1},
    {"id": 3, "name": "Joint 3 (Elbow)", "min_rad": -2.967, "max_rad": 0.0, "teleop_min": -2.9, "teleop_max": 0.0},
    {"id": 4, "name": "Joint 4 (Forearm Roll)", "min_rad": -1.745, "max_rad": 1.745, "teleop_min": -1.7, "teleop_max": 1.7},
    {"id": 5, "name": "Joint 5 (Wrist Pitch)", "min_rad": -1.22, "max_rad": 1.22, "teleop_min": -1.22, "teleop_max": 1.2},
    {"id": 6, "name": "Joint 6 (Wrist Roll)", "min_rad": -2.09439, "max_rad": 2.09439, "teleop_min": -1.5, "teleop_max": 2.0},
)
PIPER_GRIPPER_MAX_M = 0.08
PIPER_MAX_STEP_RAD = 0.08
PIPER_GRIPPER_MAX_STEP_M = 0.004
ALIGN_TOLERANCE_DEG = 18.0

LEADER_7DOF_JOINTS = (
    {"id": 1, "name": "shoulder_pan", "label": "Shoulder Pan", "norm": "m100_100"},
    {"id": 2, "name": "shoulder_lift", "label": "Shoulder Lift", "norm": "m100_100"},
    {"id": 3, "name": "elbow_flex", "label": "Elbow Flex", "norm": "m100_100"},
    {"id": 4, "name": "elbow_roll", "label": "Elbow Roll", "norm": "m100_100"},
    {"id": 5, "name": "wrist_flex", "label": "Wrist Flex", "norm": "m100_100"},
    {"id": 6, "name": "wrist_roll", "label": "Wrist Roll", "norm": "m100_100"},
    {"id": 7, "name": "gripper", "label": "Gripper", "norm": "0_100"},
)
LEADER_7DOF_IDS = tuple(j["id"] for j in LEADER_7DOF_JOINTS)

# Matches teleop_piper_so101.py covert_so101_to_piper() orientation & limits.
LEADER_TO_PIPER_MAP = (
    ("shoulder_pan", "joint1", -100.0, 100.0, 2.2, -2.2),
    ("shoulder_lift", "joint2", -100.0, 100.0, 0.0, 3.1),
    ("elbow_flex", "joint3", -100.0, 100.0, -2.9, 0.0),
    ("elbow_roll", "joint4", -100.0, 100.0, 1.7, -1.7),
    ("wrist_flex", "joint5", -100.0, 100.0, -1.22, 1.2),
    ("wrist_roll", "joint6", -100.0, 100.0, 2.0, -1.5),
    ("gripper", "gripper", 0.0, 100.0, 0.0, 0.08),
)


def decode_sts_sign_magnitude(raw: int, sign_bit: int = 15) -> int:
    """Decode Feetech sign-magnitude integer (bit 15 = sign on Present_Position)."""
    mask = (1 << sign_bit) - 1
    mag = raw & mask
    return -mag if (raw & (1 << sign_bit)) else mag


def scale_value(value: float, old_min: float, old_max: float, new_min: float, new_max: float) -> float:
    clamped = max(old_min, min(old_max, value))
    return ((clamped - old_min) / (old_max - old_min)) * (new_max - new_min) + new_min


def map_leader7dof_to_piper(action: dict[str, float]) -> dict[str, float]:
    """Map normalized 7-DOF leader output ([-100, 100] / [0, 100]) to Piper rad & m."""
    return {
        target_key: scale_value(action[f"{src_key}.pos"], old_min, old_max, new_min, new_max)
        for src_key, target_key, old_min, old_max, new_min, new_max in LEADER_TO_PIPER_MAP
    }


def _default_7dof_calibration() -> dict:
    return {
        "port": SIM_LEADER_7DOF_PORT,
        "baudrate": 1000000,
        "software_only": True,
        "joints": {
            j["name"]: {
                "id": j["id"],
                "norm": j["norm"],
                "zero_tick": 2048 if j["norm"] == "m100_100" else 0,
                "homing_offset": 0,
                "range_min": 800 if j["norm"] == "m100_100" else 0,
                "range_max": 3296 if j["norm"] == "m100_100" else 2048,
            }
            for j in LEADER_7DOF_JOINTS
        },
    }


def normalize_7dof_tick(raw_tick: int, entry: dict) -> float:
    rmin = entry["range_min"]
    rmax = entry["range_max"]
    if rmax == rmin:
        return 0.0
    clamped = max(rmin, min(rmax, raw_tick))
    if entry.get("norm") == "0_100":
        return ((clamped - rmin) / (rmax - rmin)) * 100.0
    return ((clamped - rmin) / (rmax - rmin)) * 200.0 - 100.0


class SignalSmoother:
    """EMA low-pass filter + per-step velocity limiter + deadband."""

    def __init__(self, alpha: float = 0.15, max_step: float = PIPER_MAX_STEP_RAD, deadband: float = 0.0002):
        self.alpha = max(0.01, min(1.0, float(alpha)))
        self.max_step = max_step
        self.deadband = deadband
        self.prev: dict[str, float] = {}

    def reset(self):
        self.prev.clear()

    def smooth(self, name: str, target: float, max_step: float | None = None) -> float:
        if name not in self.prev:
            self.prev[name] = target
            return target
        prev = self.prev[name]
        if abs(target - prev) < self.deadband:
            return prev
        filtered = prev + self.alpha * (target - prev)
        cap = self.max_step if max_step is None else max_step
        delta = filtered - prev
        if abs(delta) > cap:
            filtered = prev + math.copysign(cap, delta)
        self.prev[name] = filtered
        return filtered


class PiperArmDevice:
    """AgileX Piper 6-DOF + parallel gripper arm over CAN (gs_usb / socketcan) or Virtual simulation."""

    def __init__(self):
        self.port_name = None
        self.is_connected = False
        self.is_mock = True
        self.piper = None
        self.enabled = False
        self.speed_pct = 30
        self.lock = threading.Lock()

        self.joints_rad = {i: 0.0 for i in range(1, 7)}
        self.target_rad = {i: 0.0 for i in range(1, 7)}
        self.gripper_m = 0.0
        self.target_gripper_m = 0.0
        self.gripper_effort = 0.0
        self.can_hz = 0.0
        self.ctrl_mode = 0
        self.arm_status = 0
        self.err_code = 0
        self.last_rx_at = 0.0
        self.manual_goals: dict[int, float] = {}

    def connect(self, port_name: str, bitrate: int = 1000000, mock: bool = False):
        with self.lock:
            self._disconnect_locked()
            self.port_name = port_name
            if mock or not port_name or port_name == SIM_PIPER_PORT:
                self.is_connected = True
                self.is_mock = True
                self.enabled = False
                self.can_hz = 200.0
                self.ctrl_mode = 1
                self.arm_status = 0
                self.err_code = 0
                self.last_rx_at = time.monotonic()
                return True, "Connected to Virtual AgileX Piper Simulation (motors disabled)."

            try:
                self.piper = connect_piper_bus(port_name, bitrate=bitrate, piper_init=False)
                self.is_connected = True
                self.is_mock = False
                self.enabled = False
                self.last_rx_at = time.monotonic()
                return True, f"Connected to AgileX Piper on {port_name} @ {bitrate} bps (read-only)."
            except Exception as exc:
                self.piper = None
                self.is_connected = False
                self.is_mock = False
                return False, f"Failed to connect Piper on {port_name}: {exc}"

    def _disconnect_locked(self):
        self.manual_goals.clear()
        if self.piper is not None:
            try:
                self.piper.DisconnectPort()
            except Exception:
                pass
        self.piper = None
        self.is_connected = False
        self.enabled = False
        self.can_hz = 0.0

    def disconnect(self):
        with self.lock:
            self._disconnect_locked()
            return True, "Piper disconnected."

    def read_state(self) -> dict:
        with self.lock:
            if not self.is_connected:
                return self._snapshot_locked()
            if self.is_mock:
                for i in range(1, 7):
                    diff = self.target_rad[i] - self.joints_rad[i]
                    self.joints_rad[i] = self.target_rad[i] if abs(diff) < 1e-3 else self.joints_rad[i] + diff * 0.35
                g_diff = self.target_gripper_m - self.gripper_m
                self.gripper_m = self.target_gripper_m if abs(g_diff) < 1e-4 else self.gripper_m + g_diff * 0.35
                self.can_hz = 200.0
                self.last_rx_at = time.monotonic()
                return self._snapshot_locked()

            if self.piper is not None:
                try:
                    jmsg = self.piper.GetArmJointMsgs()
                    gmsg = self.piper.GetArmGripperMsgs()
                    st = self.piper.GetArmStatus().arm_status
                    js = jmsg.joint_state
                    mdegs = (js.joint_1, js.joint_2, js.joint_3, js.joint_4, js.joint_5, js.joint_6)
                    for idx, mdeg in enumerate(mdegs, start=1):
                        self.joints_rad[idx] = math.radians(mdeg / 1000.0)
                    gs = gmsg.gripper_state
                    self.gripper_m = max(0.0, min(PIPER_GRIPPER_MAX_M, gs.grippers_angle / 1_000_000.0))
                    self.gripper_effort = round(gs.grippers_effort / 1000.0, 3)
                    self.can_hz = round(float(jmsg.Hz), 1)
                    self.ctrl_mode = int(st.ctrl_mode)
                    self.arm_status = int(st.arm_status)
                    self.err_code = int(st.err_code)
                    if self.can_hz > 0:
                        self.last_rx_at = time.monotonic()
                except Exception as exc:
                    log.debug("Piper read error: %s", exc)
            return self._snapshot_locked()

    def _snapshot_unlocked(self) -> dict:
        with self.lock:
            return self._snapshot_locked()

    def _snapshot_locked(self) -> dict:
        return {
            "connected": self.is_connected,
            "is_mock": self.is_mock,
            "port": self.port_name,
            "enabled": self.enabled,
            "speed_pct": self.speed_pct,
            "can_hz": self.can_hz,
            "ctrl_mode": self.ctrl_mode,
            "arm_status": self.arm_status,
            "err_code": self.err_code,
            "joints_rad": {i: round(self.joints_rad[i], 4) for i in range(1, 7)},
            "joints_deg": {i: round(math.degrees(self.joints_rad[i]), 3) for i in range(1, 7)},
            "gripper_mm": round(self.gripper_m * 1000.0, 2),
            "gripper_m": round(self.gripper_m, 4),
            "gripper_effort": self.gripper_effort,
        }

    def fresh(self) -> bool:
        if not self.is_connected:
            return False
        if self.is_mock:
            return True
        return self.can_hz > 0 and (time.monotonic() - self.last_rx_at) <= 1.0

    def enable_can_control(self, speed_pct: int = 30) -> tuple[bool, str]:
        # Every JointCtrl sends all six goals, so they must start where the arm is: seeded from 0 (or a stale
        # teleop pose), the first one-joint move would swing every other joint there.
        state = self.read_state()
        with self.lock:
            if not self.is_connected:
                return False, "Piper is not connected."
            if not self.is_mock and not (self.can_hz > 0 and time.monotonic() - self.last_rx_at <= 1.0):
                return False, "No live joint feedback from the Piper, so Studio can't tell where it is. Check the CAN link."
            self.manual_goals.clear()
            self.target_rad = {i: state["joints_rad"][i] for i in range(1, 7)}
            self.target_gripper_m = state["gripper_m"]
            self.speed_pct = max(1, min(100, int(speed_pct)))
            if self.is_mock:
                self.enabled = True
                self.ctrl_mode = 1
                return True, f"Virtual Piper CAN control enabled ({self.speed_pct}% speed)."
            try:
                self.piper.EnableArm(motor_num=7, enable_flag=0x02)
                time.sleep(0.1)
                self.piper.MotionCtrl_2(ctrl_mode=0x01, move_mode=0x01, move_spd_rate_ctrl=self.speed_pct, is_mit_mode=0x00)
                self.enabled = True
                return True, f"Piper CAN control enabled at {self.speed_pct}% speed."
            except Exception as exc:
                return False, f"Failed to enable Piper CAN control: {exc}"

    def disable_motors(self) -> tuple[bool, str]:
        with self.lock:
            self.manual_goals.clear()
            self.enabled = False
            if self.is_mock or not self.is_connected or self.piper is None:
                return True, "Piper motors disabled."
            try:
                self.piper.EnableArm(motor_num=7, enable_flag=0x01)
                return True, "Piper motors disabled."
            except Exception as exc:
                return False, f"Failed to disable Piper motors: {exc}"

    def clear_errors(self) -> tuple[bool, str]:
        with self.lock:
            if not self.is_connected:
                return False, "Piper is not connected."
            if self.is_mock:
                self.err_code = 0
                self.arm_status = 0
                return True, "Virtual Piper errors cleared."
            try:
                self.piper.JointConfig(joint_num=0, clear_err=0xAE)
                return True, "Sent clear_err=0xAE to Piper."
            except Exception as exc:
                return False, f"Failed to clear Piper errors: {exc}"

    def set_zero(self, joints: list[int]) -> tuple[bool, str]:
        valid = [int(j) for j in joints if 1 <= int(j) <= 6]
        if not valid:
            return False, "Specify joint numbers in 1..6."
        with self.lock:
            if not self.is_connected:
                return False, "Piper is not connected."
            if self.is_mock:
                for j in valid:
                    self.joints_rad[j] = 0.0
                    self.target_rad[j] = 0.0
                return True, f"Virtual Piper zero-calibrated joints {valid}."
            try:
                for j in valid:
                    self.piper.JointConfig(joint_num=j, set_zero=0xAE)
                    time.sleep(0.05)
                return True, f"Committed zero calibration (0xAE) to Piper flash for joints {valid}."
            except Exception as exc:
                return False, f"Failed to zero-calibrate Piper: {exc}"

    def set_manual_goal(self, joint_id: int, value: float):
        """Queue manual target: joint_id 1..6 in degrees, joint_id 7 (gripper) in mm."""
        with self.lock:
            if joint_id == 7:
                self.manual_goals[7] = max(0.0, min(80.0, float(value))) / 1000.0
            elif 1 <= joint_id <= 6:
                spec = PIPER_JOINTS[joint_id - 1]
                rad = max(spec["min_rad"], min(spec["max_rad"], math.radians(float(value))))
                self.manual_goals[joint_id] = rad

    def step_manual_goals(self):
        with self.lock:
            if not self.is_connected or not self.enabled or not self.manual_goals:
                return
            changed = False
            for jid in list(self.manual_goals):
                goal = self.manual_goals[jid]
                if jid == 7:
                    diff = goal - self.target_gripper_m
                    if abs(diff) <= PIPER_GRIPPER_MAX_STEP_M:
                        self.target_gripper_m = goal
                        del self.manual_goals[7]
                    else:
                        self.target_gripper_m += math.copysign(PIPER_GRIPPER_MAX_STEP_M, diff)
                    changed = True
                else:
                    diff = goal - self.target_rad[jid]
                    if abs(diff) <= PIPER_MAX_STEP_RAD:
                        self.target_rad[jid] = goal
                        del self.manual_goals[jid]
                    else:
                        self.target_rad[jid] += math.copysign(PIPER_MAX_STEP_RAD, diff)
                    changed = True
            if changed:
                self._send_targets_locked()

    def write_targets_rad(self, targets: dict[str, float]):
        with self.lock:
            if not self.is_connected or not self.enabled:
                return
            for i in range(1, 7):
                spec = PIPER_JOINTS[i - 1]
                self.target_rad[i] = max(spec["min_rad"], min(spec["max_rad"], float(targets[f"joint{i}"])))
            self.target_gripper_m = max(0.0, min(PIPER_GRIPPER_MAX_M, float(targets["gripper"])))
            self._send_targets_locked()

    def _send_targets_locked(self):
        if self.is_mock or self.piper is None:
            return
        mdegs = [round(math.degrees(self.target_rad[i]) * 1000) for i in range(1, 7)]
        self.piper.JointCtrl(*mdegs)
        gripper_um = round(self.target_gripper_m * 1_000_000)
        self.piper.GripperCtrl(gripper_angle=gripper_um, gripper_effort=1000, gripper_code=0x01)


class Leader7DofDevice:
    """7-DOF Feetech STS3215 leader arm with bit-15 sign-magnitude decoding & calibration JSON."""

    def __init__(self, calib_path: str = LEADER_7DOF_CALIB_PATH):
        self.calib_path = calib_path
        self.port_name = None
        self.serial = None
        self.is_connected = False
        self.is_mock = True
        self.lock = threading.Lock()
        self.positions = {j["id"]: 2048 if j["norm"] == "m100_100" else 0 for j in LEADER_7DOF_JOINTS}
        self.read_ok_at = {j["id"]: 0.0 for j in LEADER_7DOF_JOINTS}
        self.calibration = self._load_calibration()

    def _load_calibration(self) -> dict:
        if os.path.exists(self.calib_path):
            try:
                with open(self.calib_path) as f:
                    data = json.load(f)
                if isinstance(data, dict) and "joints" in data:
                    return data
            except Exception as exc:
                log.warning("Failed to load 7-DOF calibration %s: %s", self.calib_path, exc)
        return _default_7dof_calibration()

    def connect(self, port_name: str, baudrate: int = 1000000, mock: bool = False):
        with self.lock:
            self._disconnect_locked()
            self.port_name = port_name
            if mock or not port_name or port_name == SIM_LEADER_7DOF_PORT:
                self.is_connected = True
                self.is_mock = True
                now = time.monotonic()
                self.read_ok_at = {sid: now for sid in LEADER_7DOF_IDS}
                return True, "Connected to Virtual 7-DOF Leader Simulation."
            try:
                self.serial = serial.Serial(port_name, baudrate=baudrate, timeout=0.015)
                self.is_connected = True
                self.is_mock = False
                for sid in LEADER_7DOF_IDS:
                    self.serial.write(packet_set_torque(sid, False))
                    time.sleep(0.002)
                return True, f"Connected to 7-DOF Feetech Leader on {port_name} @ {baudrate} bps."
            except Exception as exc:
                self.serial = None
                self.is_connected = False
                self.is_mock = False
                return False, f"Failed to open 7-DOF Leader port {port_name}: {exc}"

    def _disconnect_locked(self):
        if self.serial and self.serial.is_open:
            try:
                self.serial.close()
            except Exception:
                pass
        self.serial = None
        self.is_connected = False

    def disconnect(self):
        with self.lock:
            self._disconnect_locked()
            return True, "7-DOF Leader disconnected."

    def _read_present_pos(self, sid: int) -> int | None:
        self.serial.reset_input_buffer()
        self.serial.write(packet_read(sid, ADDR_PRESENT_POSITION, 2))
        t0 = time.perf_counter()
        buf = bytearray()
        while time.perf_counter() - t0 < READ_TIMEOUT_S:
            if self.serial.in_waiting:
                buf.extend(self.serial.read(self.serial.in_waiting))
                parsed = parse_response(bytes(buf))
                if parsed and parsed[0] == sid and len(parsed[2]) >= 2:
                    raw = parsed[2][0] | (parsed[2][1] << 8)
                    return decode_sts_sign_magnitude(raw, sign_bit=15)
            time.sleep(0.0003)
        return None

    def read_positions(self) -> dict[int, int]:
        with self.lock:
            if not self.is_connected or self.is_mock:
                return dict(self.positions)
            if self.serial and self.serial.is_open:
                now = time.monotonic()
                for sid in LEADER_7DOF_IDS:
                    try:
                        val = self._read_present_pos(sid)
                    except Exception:
                        val = None
                    if val is not None:
                        self.positions[sid] = val
                        self.read_ok_at[sid] = now
            return dict(self.positions)

    def fresh(self, max_age_s: float = READ_MAX_AGE_S) -> bool:
        if not self.is_connected:
            return False
        if self.is_mock:
            return True
        now = time.monotonic()
        return all((now - t) <= max_age_s for t in self.read_ok_at.values())

    def normalized_action(self, pos: dict[int, int] | None = None) -> dict[str, float]:
        """Normalised action from pos (a reading already taken), else from a fresh bus read."""
        pos = self.read_positions() if pos is None else pos
        cal_joints = self.calibration["joints"]
        return {
            f"{j['name']}.pos": normalize_7dof_tick(pos[j["id"]], cal_joints[j["name"]])
            for j in LEADER_7DOF_JOINTS
        }

    def set_mock_positions(self, pos_by_id: dict[int, int]):
        with self.lock:
            for sid, val in pos_by_id.items():
                if sid in self.positions:
                    self.positions[sid] = int(val)


class PiperTeleopManager:
    """Coordinates 7-DOF Feetech Leader -> AgileX Piper CAN calibration and teleoperation."""

    def __init__(self, calib_path: str = LEADER_7DOF_CALIB_PATH):
        self.leader = Leader7DofDevice(calib_path=calib_path)
        self.follower = PiperArmDevice()
        self.smoother = SignalSmoother()
        self.is_mirroring = False
        self.is_sweeping = False
        self.sweep_data: dict[int, dict[str, int]] = {}
        self.estopped = False
        self.fault: str | None = None
        self.latency_ms = 0.0
        self.mirror_started_at = 0.0
        self.mirror_start_pose: dict[str, float] = {}
        self.last_leader_pos: dict[int, int] = dict(self.leader.positions)
        self.last_follower_state: dict | None = None

    def has_connected_arm(self) -> bool:
        return self.leader.is_connected or self.follower.is_connected

    def step(self):
        t0 = time.perf_counter()
        leader_pos = self.leader.read_positions()
        follower_state = self.follower.read_state()
        self.last_leader_pos, self.last_follower_state = leader_pos, follower_state

        if self.is_sweeping:
            for sid, val in leader_pos.items():
                entry = self.sweep_data.setdefault(sid, {"min": val, "max": val})
                entry["min"] = min(entry["min"], val)
                entry["max"] = max(entry["max"], val)

        if self.is_mirroring and not self.estopped:
            if not self.leader.fresh() or not self.follower.fresh() or self.follower.err_code != 0:
                self.stop_teleop(fault="Live feed stale or Piper reported an error: mirroring stopped.")
            else:
                action = self.leader.normalized_action(leader_pos)
                targets = map_leader7dof_to_piper(action)
                elapsed = time.monotonic() - self.mirror_started_at
                blend = min(1.0, elapsed / SOFT_START_S) if SOFT_START_S > 0 else 1.0
                blended = {
                    k: self.mirror_start_pose[k] + blend * (targets[k] - self.mirror_start_pose[k])
                    for k in targets
                }
                smoothed = {
                    k: self.smoother.smooth(k, v, max_step=PIPER_GRIPPER_MAX_STEP_M if k == "gripper" else PIPER_MAX_STEP_RAD)
                    for k, v in blended.items()
                }
                self.follower.write_targets_rad(smoothed)
        elif not self.estopped:
            self.follower.step_manual_goals()

        self.latency_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        return leader_pos, follower_state

    def readiness(self, leader_pos: dict[int, int] | None = None, follower_state: dict | None = None) -> dict:
        action = self.leader.normalized_action(leader_pos)
        leader_targets = map_leader7dof_to_piper(action)
        f_state = follower_state or self.follower.read_state()
        f_rad = f_state["joints_rad"]

        offsets_deg = {}
        aligned = {}
        for i in range(1, 7):
            delta_deg = round(math.degrees(leader_targets[f"joint{i}"] - f_rad[i]), 1)
            offsets_deg[str(i)] = delta_deg
            aligned[str(i)] = abs(delta_deg) <= ALIGN_TOLERANCE_DEG

        ldr_ok = self.leader.fresh()
        flw_ok = self.follower.fresh() and f_state["err_code"] == 0
        estop_clear = not self.estopped and not self.is_sweeping
        ready = ldr_ok and flw_ok and estop_clear and all(aligned.values())
        return {
            "ready": ready,
            "tolerance_deg": ALIGN_TOLERANCE_DEG,
            "checks": {
                "leader": ldr_ok,
                "follower": flw_ok,
                "estop_clear": estop_clear,
            },
            "aligned": aligned,
            "joint_offsets_deg": offsets_deg,
        }

    def start_teleop(self, alpha: float | None = None, speed_pct: int | None = None) -> tuple[bool, str]:
        if self.estopped:
            return False, "E-STOP is latched. Reset E-STOP before starting teleoperation."
        if self.is_sweeping:
            return False, "Finish the leader range sweep before starting teleoperation."
        r = self.readiness()
        if not r["ready"]:
            return False, "Pre-flight checks are not green yet (align J1-J6 within 18 deg and ensure live CAN/Serial)."
        if alpha is not None:
            self.smoother.alpha = max(0.05, min(1.0, float(alpha)))
        ok, msg = self.follower.enable_can_control(speed_pct=speed_pct or self.follower.speed_pct)
        if not ok:
            return False, msg
        f_state = self.follower.read_state()
        self.mirror_start_pose = {
            **{f"joint{i}": f_state["joints_rad"][i] for i in range(1, 7)},
            "gripper": f_state["gripper_m"],
        }
        self.smoother.reset()
        self.mirror_started_at = time.monotonic()
        self.is_mirroring = True
        self.fault = None
        return True, "AgileX Piper live teleoperation started (2.0s soft-start)."

    def stop_teleop(self, fault: str | None = None) -> str:
        self.is_mirroring = False
        if fault:
            self.fault = fault
        return fault or "Piper teleoperation stopped."

    def capture_leader_neutral(self) -> dict:
        pos = self.leader.read_positions()
        cal = copy.deepcopy(self.leader.calibration)
        cal["port"] = self.leader.port_name or cal.get("port")
        for j in LEADER_7DOF_JOINTS:
            cal["joints"][j["name"]]["zero_tick"] = pos[j["id"]]
        self.leader.calibration = cal
        return {"success": True, "message": "Captured 7-DOF leader neutral ticks.", "calibration": cal}

    def start_leader_sweep(self) -> dict:
        pos = self.leader.read_positions()
        self.sweep_data = {sid: {"min": val, "max": val} for sid, val in pos.items()}
        self.is_sweeping = True
        return {"success": True, "message": "Range sweep active: move all 7 leader joints through full limits."}

    def stop_leader_sweep(self) -> dict:
        self.is_sweeping = False
        cal = copy.deepcopy(self.leader.calibration)
        for j in LEADER_7DOF_JOINTS:
            sid = j["id"]
            if sid in self.sweep_data:
                cal["joints"][j["name"]]["range_min"] = self.sweep_data[sid]["min"]
                cal["joints"][j["name"]]["range_max"] = self.sweep_data[sid]["max"]
        self.leader.calibration = cal
        return {"success": True, "message": "Updated 7-DOF leader limits from sweep.", "calibration": cal}

    def save_leader_calibration(self) -> dict:
        os.makedirs(os.path.dirname(self.leader.calib_path), exist_ok=True)
        tmp = self.leader.calib_path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.leader.calibration, f, indent=2)
        os.replace(tmp, self.leader.calib_path)
        return {"success": True, "message": f"Saved 7-DOF leader calibration to {self.leader.calib_path}."}

    def emergency_stop(self) -> bool:
        self.is_mirroring = False
        self.is_sweeping = False
        self.estopped = True
        self.fault = "E-stop pressed"
        ok, _ = self.follower.disable_motors()
        return ok

    def reset_emergency_stop(self):
        self.estopped = False
        if self.fault == "E-stop pressed":
            self.fault = None

    def telemetry(self) -> dict:
        """Built from step()'s last readings, with no bus or USB I/O: server.py calls it on the event loop
        every frame, where a 7-servo read (or a USB scan for CAN adapters) would stall the SO-101 pairs too."""
        leader_pos = dict(self.last_leader_pos)
        follower_state = self.last_follower_state or self.follower._snapshot_unlocked()
        action = self.leader.normalized_action(leader_pos)
        leader_targets = map_leader7dof_to_piper(action)
        return {
            "leader": {
                "connected": self.leader.is_connected,
                "is_mock": self.leader.is_mock,
                "port": self.leader.port_name,
                "positions": leader_pos,
                "normalized": {k.replace(".pos", ""): round(v, 1) for k, v in action.items()},
                "target_rad": {k: round(v, 4) for k, v in leader_targets.items()},
                "calibration": self.leader.calibration,
                "is_sweeping": self.is_sweeping,
                "sweep_data": self.sweep_data,
            },
            "follower": follower_state,
            "mirroring": self.is_mirroring,
            "estopped": self.estopped,
            "fault": self.fault,
            "latency_ms": self.latency_ms,
            "alpha": self.smoother.alpha,
            "readiness": self.readiness(leader_pos, follower_state),
        }
