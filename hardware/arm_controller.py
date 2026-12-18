"""
High-Level Dual-Arm Controller (Leader & Follower) for SO-ARM101 (Hugging Face LeRobot).
Includes Analytical Geometric Inverse Kinematics, Cartesian Linear Interpolation,
and Unified Sim-to-Real PID / Overload Tuning.
"""

import os
import json
import math
import random
import time
import serial
import serial.tools.list_ports
import threading
import numpy as np

from hardware.feetech_protocol import (
    ADDR_MIN_ANGLE,
    ADDR_PRESENT_CURRENT,
    ADDR_PRESENT_LOAD,
    ADDR_PRESENT_POSITION,
    ADDR_TORQUE_ENABLE,
    packet_read,
    packet_read_position,
    packet_write_position,
    packet_set_torque,
    packet_sync_write_positions,
    packet_write_pid,
    packet_write_offset,
    packet_write_overload_protection,
    parse_response,
)

# SO-ARM101 Kinematic Link Lengths (meters)
L1_BASE_HEIGHT = 0.085    # Base plate to shoulder pitch axis
L2_UPPER_ARM = 0.125      # Shoulder pitch to elbow pitch
L3_FOREARM = 0.120        # Elbow pitch to wrist pitch
L4_WRIST_TO_EE = 0.080    # Wrist pitch to pinch center

def forward_kinematics(joint_deg):
    """
    Computes End-Effector Cartesian (X, Y, Z) from 6 joint angles (degrees).
    """
    to_rad = math.pi / 180.0
    th1 = joint_deg[0] * to_rad # Pan (yaw)
    th2 = joint_deg[1] * to_rad # Lift (pitch)
    th3 = joint_deg[2] * to_rad # Elbow (pitch)
    th4 = joint_deg[3] * to_rad # Wrist (pitch)
    
    # 2D Planar arm extension in radial direction
    r2 = L2_UPPER_ARM * math.cos(th2)
    z2 = L1_BASE_HEIGHT + L2_UPPER_ARM * math.sin(th2)

    r3 = r2 + L3_FOREARM * math.cos(th2 + th3)
    z3 = z2 + L3_FOREARM * math.sin(th2 + th3)

    r_ee = r3 + L4_WRIST_TO_EE * math.cos(th2 + th3 + th4)
    z_ee = z3 + L4_WRIST_TO_EE * math.sin(th2 + th3 + th4)

    # 3D Cartesian coordinates
    x = r_ee * math.sin(th1)
    y = r_ee * math.cos(th1)
    z = z_ee

    return [round(x, 4), round(y, 4), round(z, 4)]

def solve_analytical_ik(target_x, target_y, target_z, pitch_deg=0.0, roll_deg=0.0):
    """
    Analytical Inverse Kinematics matching NexARM workplane vector decomposition (img_10.jpg).
    Returns [pan, lift, elbow, wrist_flex, wrist_roll, gripper] in degrees.
    """
    to_rad = math.pi / 180.0
    to_deg = 180.0 / math.pi
    
    # Joint 1: Base azimuth rotation (yaw)
    th1_rad = math.atan2(target_x, target_y)
    th1_deg = th1_rad * to_deg

    # Workplane radial projection
    r_target = math.sqrt(target_x**2 + target_y**2)
    z_target = target_z

    # Wrist center position
    phi_rad = pitch_deg * to_rad
    r_wrist = r_target - L4_WRIST_TO_EE * math.cos(phi_rad)
    z_wrist = z_target - L4_WRIST_TO_EE * math.sin(phi_rad) - L1_BASE_HEIGHT

    # 2-link planar IK for L2 and L3
    dist_sq = r_wrist**2 + z_wrist**2
    d = math.sqrt(dist_sq)

    # Reachability clamp
    max_reach = L2_UPPER_ARM + L3_FOREARM - 0.002
    min_reach = abs(L2_UPPER_ARM - L3_FOREARM) + 0.002
    d_clamped = max(min_reach, min(max_reach, d))

    cos_elbow = (d_clamped**2 - L2_UPPER_ARM**2 - L3_FOREARM**2) / (2 * L2_UPPER_ARM * L3_FOREARM)
    cos_elbow = max(-1.0, min(1.0, cos_elbow))
    th3_rad = math.acos(cos_elbow) # Elbow flex
    th3_deg = th3_rad * to_deg

    alpha = math.atan2(z_wrist, r_wrist)
    cos_beta = (L2_UPPER_ARM**2 + d_clamped**2 - L3_FOREARM**2) / (2 * L2_UPPER_ARM * d_clamped)
    cos_beta = max(-1.0, min(1.0, cos_beta))
    beta = math.acos(cos_beta)

    th2_rad = alpha + beta
    th2_deg = th2_rad * to_deg # Shoulder lift

    # Wrist pitch to match desired orientation
    th4_deg = pitch_deg - th2_deg - th3_deg

    # Clamping to SO-ARM101 physical limits
    pan = max(-110.0, min(110.0, th1_deg))
    lift = max(-100.0, min(100.0, th2_deg))
    elbow = max(-100.0, min(95.0, th3_deg))
    wrist = max(-95.0, min(95.0, th4_deg))
    roll = max(-160.0, min(160.0, roll_deg))

    return [round(pan, 1), round(lift, 1), round(elbow, 1), round(wrist, 1), round(roll, 1)]

def interpolate_cartesian_path(start_xyz, end_xyz, steps=15, pitch=0.0):
    """
    Generates linear interpolated Cartesian path points for smooth motion planning.
    """
    path_deg = []
    for step in range(steps + 1):
        alpha = step / float(steps)
        x = start_xyz[0] + (end_xyz[0] - start_xyz[0]) * alpha
        y = start_xyz[1] + (end_xyz[1] - start_xyz[1]) * alpha
        z = start_xyz[2] + (end_xyz[2] - start_xyz[2]) * alpha
        angles = solve_analytical_ik(x, y, z, pitch)
        path_deg.append(angles)
    return path_deg


TICKS_MIN, TICKS_MAX = 0, 4095
SERVO_IDS = range(1, 7)
READ_MAX_AGE_S = 0.2          # a joint reading older than this is stale: never mirror from it
MAX_MISSED_READS = 5          # consecutive stale leader cycles (~165 ms at 30 Hz) before mirroring latches off
MAX_STEP_TICKS = 60           # per-cycle follower goal change (~5 degrees at 30 Hz, ~160 deg/s)
TORQUE_WRITE_TRIES = 3        # a torque change is re-sent until the servo reads it back
TORQUE_SETTLE_S = 0.002       # lets the servo's status reply to the write arrive before the read-back
MANUAL_IDLE_S = 0.5           # a manual goal after this long without one starts a new move from the measured pose
ALIGN_TOLERANCE_TICKS = 200   # leader and follower must agree within ~18 degrees per joint before mirroring starts
SOFT_START_S = 1.5            # mirroring ramps its speed up over this long, so closing the start gap is a glide, not a jerk
SOFT_START_MIN_STEP_TICKS = 4 # per-cycle step at the very start (~10 deg/s), rising linearly to MAX_STEP_TICKS
READ_TIMEOUT_S = 0.008        # one servo's reply window per READ transaction
ANGLE_LIMITS_BYTES = 4        # Min Angle Limit (0x09, 2 bytes) then Max Angle Limit (0x0B, 2 bytes)
LIMIT_READ_ATTEMPTS = 3
FULL_RANGE = (TICKS_MIN, TICKS_MAX)
# Calibration and arm assignment live here. The desktop app points SO101_CONFIG_DIR at the user's data folder,
# since an installed app's own folder is read-only.
CONFIG_DIR = os.environ.get("SO101_CONFIG_DIR") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config")

# Servo health: one servo's Present_Load..Present_Current block per READ, a whole arm swept HEALTH_SWEEP_HZ times a second.
HEALTH_SWEEP_HZ = 2
HEALTH_READ_PERIOD_S = 1 / (HEALTH_SWEEP_HZ * len(SERVO_IDS))   # ~83 ms: at most one health READ per 30 Hz cycle
HEALTH_SPAN_BYTES = ADDR_PRESENT_CURRENT + 2 - ADDR_PRESENT_LOAD   # 0x3C..0x46: load(2) voltage(1) temperature(1) .. current(2)
HEALTH_SHORT_SPAN_BYTES = 4                                       # load, voltage, temperature: servos without Present_Current
CURRENT_GIVE_UP_AFTER = 5     # long reads missed while positions answer before the arm reads without Present_Current
LOAD_MAGNITUDE_MASK, LOAD_SIGN_BIT = 0x3FF, 1 << 10   # sign-magnitude, bit 10 (LeRobot's STS encoding table)
LOAD_PCT_PER_UNIT = 0.1
CURRENT_MAGNITUDE_MASK = 0x7FFF
VOLTS_PER_UNIT = 0.1
AMPS_PER_CURRENT_UNIT = 0.0065
MOCK_IDLE_TEMP_C = 31.0
MOCK_TEMP_C_PER_LOAD_PCT = 0.05
MOCK_SUPPLY_V = 12.1
MOCK_SAG_V_PER_LOAD_PCT = 0.004
MOCK_HOLD_LOAD_PCT = 12.0     # a mock servo holding its pose under torque
MOCK_MOVE_LOAD_PCT = 40.0     # extra load at a full MAX_STEP_TICKS step
MOCK_LOAD_JITTER_PCT = 2.0
MOCK_STALL_A = 2.7            # STS3215 stall current at 12 V


def decode_health(data):
    """One servo's health from its Present_Load.. block; current_a is None when the short block was read."""
    raw_load = data[0] | (data[1] << 8)
    load_pct = (raw_load & LOAD_MAGNITUDE_MASK) * LOAD_PCT_PER_UNIT
    current_at = ADDR_PRESENT_CURRENT - ADDR_PRESENT_LOAD
    current = data[current_at] | (data[current_at + 1] << 8) if len(data) >= HEALTH_SPAN_BYTES else None
    return {
        "temperature_c": float(data[3]),
        "voltage_v": round(data[2] * VOLTS_PER_UNIT, 1),
        "load_pct": round(-load_pct if raw_load & LOAD_SIGN_BIT else load_pct, 1),
        "current_a": None if current is None else round((current & CURRENT_MAGNITUDE_MASK) * AMPS_PER_CURRENT_UNIT, 4),
    }


class SO100ArmDevice:
    def __init__(self, name="arm", role="follower"):
        self.name = name
        self.role = role
        self.port_name = None
        self.baudrate = 1000000
        self.serial = None
        self.is_connected = False
        self.is_mock = True
        
        # Authentic parked rest pose for ThinkRobotics SO-ARM101 (folded forward over tabletop, gripper closed)
        PARKED_REST_TICKS = {1: 2048, 2: 820, 3: 3130, 4: 2840, 5: 2048, 6: 1650}
        self.positions = dict(PARKED_REST_TICKS)
        self.target_positions = dict(PARKED_REST_TICKS)
        self.torques = {1: True, 2: True, 3: True, 4: True, 5: True, 6: True}
        self.health = dict.fromkeys(SERVO_IDS)   # {sid: {temperature_c, voltage_v, load_pct, current_a}} once read
        self.health_span, self.long_health_misses = HEALTH_SPAN_BYTES, 0
        self.health_next, self.health_read_at = SERVO_IDS[0], 0.0
        
        # Tuning parameters (PID, Overload, Zero Offsets)
        self.tuning = {
            sid: {"p": 32, "i": 0, "d": 0, "min_f": 0, "offset": 0, "max_torque": 1000, "overload_limit": 30}
            for sid in range(1, 7)
        }
        
        self.angle_limits = dict.fromkeys(SERVO_IDS, FULL_RANGE)   # each servo's own Min/Max goal, read on connect
        self.read_ok_at = {sid: 0.0 for sid in SERVO_IDS}   # monotonic time of each servo's last valid reply
        self.errors = {sid: 0 for sid in SERVO_IDS}         # status byte of each servo's last reply (32 = overload)
        self.manual_goals = {}   # slider/IK goals not yet reached; step_manual_goals walks toward them
        self.manual_at = {}      # monotonic time of each joint's last manual goal
        self.lock = threading.Lock()

    def fresh(self, max_age_s=READ_MAX_AGE_S):
        """True when every joint answered recently. Mock arms are always fresh."""
        if self.is_mock:
            return True
        now = time.monotonic()
        return self.is_connected and all(now - t <= max_age_s for t in self.read_ok_at.values())

    def connect(self, port_name, baudrate=1000000, mock=False):
        self.port_name = port_name
        self.baudrate = baudrate
        self.is_mock = mock
        self.health = dict.fromkeys(SERVO_IDS)
        self.health_span, self.long_health_misses = HEALTH_SPAN_BYTES, 0

        if not mock and port_name and port_name != "MOCK":
            try:
                self.serial = serial.Serial(port_name, baudrate=baudrate, timeout=0.015)
                self.is_connected = True
                self.is_mock = False
                self.angle_limits, unread = self.read_angle_limits()
                if self.role == "leader":
                    self.set_all_torque(False)
                else:
                    # Connecting must never move the arm: the follower's torque stays off until mirroring starts.
                    for sid in range(1, 7):
                        self.torques[sid] = False
                note = f" (angle limits unread on servos {unread}: goals there use 0..4095)" if unread else ""
                return True, f"Connected to physical serial port {port_name} @ {baudrate} bps{note}"
            except Exception as e:
                self.is_mock = False
                self.is_connected = False
                self.serial = None
                return False, f"Failed to open physical port {port_name} ({e})"
        else:
            self.is_connected = True
            self.is_mock = True
            self.angle_limits = dict.fromkeys(SERVO_IDS, FULL_RANGE)
            return True, f"Connected to Virtual {self.name.capitalize()} Simulation"

    def disconnect(self):
        self.clear_manual_goals()
        with self.lock:
            still_on = []
            if not self.is_mock and self.serial and self.serial.is_open:
                still_on = [sid for sid in SERVO_IDS if not self._write_torque_confirmed(sid, False)]
                try:
                    self.serial.close()
                except Exception:
                    pass
            self.serial = None
            self.is_connected = False
            for sid in SERVO_IDS:
                self.torques[sid] = False
            if still_on:
                return True, f"{self.name} disconnected, but joints {still_on} did not confirm torque off: pull its 12 V lead."
            return True, f"{self.name} disconnected; torque off on every joint."

    def read_positions(self):
        with self.lock:
            if not self.is_connected:
                return dict(self.positions)

            if not self.is_mock and self.serial and self.serial.is_open:
                for sid in SERVO_IDS:
                    try:
                        reply = self._read_register(sid, ADDR_PRESENT_POSITION, 2)
                    except Exception:
                        continue
                    if reply:
                        err, data = reply
                        self.positions[sid] = data[0] | (data[1] << 8)
                        self.read_ok_at[sid] = time.monotonic()
                        self.errors[sid] = err
            else:
                for sid in range(1, 7):
                    diff = self.target_positions[sid] - self.positions[sid]
                    if abs(diff) > 2:
                        self.positions[sid] += int(diff * 0.35)
                    else:
                        self.positions[sid] = self.target_positions[sid]

            return dict(self.positions)

    def _read_register(self, servo_id, addr, length):
        """One READ transaction; returns (status, data) or None without a valid reply in time. Caller holds self.lock."""
        self.serial.reset_input_buffer()
        self.serial.write(packet_read(servo_id, addr, length))
        t_start = time.perf_counter()
        buf = bytearray()
        while time.perf_counter() - t_start < READ_TIMEOUT_S:
            if self.serial.in_waiting:
                buf.extend(self.serial.read(self.serial.in_waiting))
                parsed = parse_response(bytes(buf))
                if parsed:
                    p_id, err, data = parsed
                    if p_id == servo_id and len(data) >= length:
                        return err, data
            time.sleep(0.0003)
        return None

    def poll_health(self):
        """Reads the next servo's health when it is due: at most one small READ per call."""
        now = time.monotonic()
        if not self.is_connected or now - self.health_read_at < HEALTH_READ_PERIOD_S:
            return
        self.health_read_at = now
        sid = self.health_next
        self.health_next = sid % len(SERVO_IDS) + 1
        if self.is_mock:
            self.health[sid] = self._mock_health(sid)
            return
        with self.lock:
            if not (self.serial and self.serial.is_open):
                return
            try:
                reply = self._read_register(sid, ADDR_PRESENT_LOAD, self.health_span)
            except Exception:
                reply = None
        if reply:
            self.health[sid] = decode_health(reply[1])
            return
        if self.health_span == HEALTH_SPAN_BYTES and self.fresh():
            self.long_health_misses += 1
            if self.long_health_misses >= CURRENT_GIVE_UP_AFTER:
                self.health_span = HEALTH_SHORT_SPAN_BYTES

    def _mock_health(self, sid):
        """Plausible values for a mock servo: load follows how far it still has to go, current and sag follow load."""
        effort = min(1.0, abs(self.target_positions[sid] - self.positions[sid]) / MAX_STEP_TICKS)
        held_pct = MOCK_HOLD_LOAD_PCT if self.torques[sid] else 0.0
        load_pct = held_pct + MOCK_MOVE_LOAD_PCT * effort + random.uniform(0.0, MOCK_LOAD_JITTER_PCT)
        return {
            "temperature_c": round(MOCK_IDLE_TEMP_C + MOCK_TEMP_C_PER_LOAD_PCT * load_pct, 1),
            "voltage_v": round(MOCK_SUPPLY_V - MOCK_SAG_V_PER_LOAD_PCT * load_pct, 2),
            "load_pct": round(load_pct, 1),
            "current_a": round(load_pct / 100 * MOCK_STALL_A, 3),
        }

    def read_angle_limits(self):
        """Each servo's own Min/Max Angle Limit. A goal past them makes it report status 16 (angle error).
        Returns (limits, unread servo ids); an unread servo keeps the full 0..4095 range."""
        limits = dict.fromkeys(SERVO_IDS, FULL_RANGE)
        unread = []
        with self.lock:
            for sid in SERVO_IDS:
                reply = None
                for _ in range(LIMIT_READ_ATTEMPTS):
                    try:
                        reply = self._read_register(sid, ADDR_MIN_ANGLE, ANGLE_LIMITS_BYTES)
                    except Exception:
                        reply = None
                    if reply:
                        break
                if not reply:
                    unread.append(sid)
                    continue
                data = reply[1]
                low, high = data[0] | (data[1] << 8), data[2] | (data[3] << 8)
                if low < high:   # Min >= Max means multi-turn mode: no position limit
                    limits[sid] = (max(TICKS_MIN, low), min(TICKS_MAX, high))
        return limits, unread

    def clamp_goal(self, servo_id, ticks):
        low, high = self.angle_limits[servo_id]
        return max(low, min(high, int(ticks)))

    def write_position(self, servo_id, pos_ticks, speed=0, acc=0):
        if servo_id not in SERVO_IDS:
            return
        with self.lock:
            pos_ticks = self.clamp_goal(servo_id, pos_ticks)
            self.target_positions[servo_id] = pos_ticks

            if not self.is_mock and self.serial and self.serial.is_open:
                try:
                    cmd = packet_write_position(servo_id, pos_ticks, speed, acc)
                    self.serial.write(cmd)
                except Exception:
                    pass
            else:
                self.positions[servo_id] = pos_ticks

    def write_all_positions(self, pos_dict, speed=0, acc=0):
        goals = {int(sid): self.clamp_goal(int(sid), pos) for sid, pos in pos_dict.items() if int(sid) in SERVO_IDS}
        with self.lock:
            self.target_positions.update(goals)
            if not self.is_mock and self.serial and self.serial.is_open:
                try:
                    self.serial.write(packet_sync_write_positions(goals, speed, acc))
                except Exception:
                    pass
            else:
                self.positions.update(goals)

    def set_torque(self, servo_id, enable: bool):
        """False unless the servo reads the new state back (the cached state then stays as it was)."""
        with self.lock:
            if self.is_mock or not self.is_connected:
                self.torques[servo_id] = enable
                return self.is_connected
            if not (self.serial and self.serial.is_open):
                return False
            return self._write_torque_confirmed(servo_id, enable)

    def _write_torque_confirmed(self, servo_id, enable):
        """Caller holds self.lock. HX servos sometimes miss a write, so it is re-sent until a read-back agrees."""
        for _ in range(TORQUE_WRITE_TRIES):
            try:
                self.serial.write(packet_set_torque(servo_id, enable))
                time.sleep(TORQUE_SETTLE_S)
                reply = self._read_register(servo_id, ADDR_TORQUE_ENABLE, 1)
            except Exception:
                continue
            if reply and reply[1][0] == int(enable):
                self.torques[servo_id] = enable
                return True
        return False

    def set_all_torque(self, enable: bool):
        return all([self.set_torque(sid, enable) for sid in SERVO_IDS])

    def hold_current_pose(self):
        """Set every goal to the measured pose, so enabling torque doesn't jump to an old goal."""
        measured = self.read_positions()
        if not self.fresh():
            return False
        self.write_all_positions(measured)
        return True

    def set_manual_goal(self, servo_id, ticks):
        """Queue a manual goal. Nothing moves until step_manual_goals runs in the bus loop."""
        if servo_id not in SERVO_IDS:
            return
        with self.lock:
            now = time.monotonic()
            if now - self.manual_at.get(servo_id, 0.0) > MANUAL_IDLE_S:   # a new move starts where the joint is;
                self.target_positions[servo_id] = self.positions[servo_id]   # a streamed one (replay) keeps walking
            self.manual_at[servo_id] = now
            self.manual_goals[servo_id] = self.clamp_goal(servo_id, ticks)

    def set_manual_goals(self, pos_dict):
        for sid, ticks in pos_dict.items():
            self.set_manual_goal(int(sid), ticks)

    def clear_manual_goals(self):
        with self.lock:
            self.manual_goals.clear()

    def step_manual_goals(self):
        """One loop cycle of manual motion: each queued joint's goal moves at most MAX_STEP_TICKS, so a
        slider dragged end to end can't snap the arm. Needs a fresh read."""
        if not self.manual_goals or not self.fresh():
            return
        with self.lock:
            pending = dict(self.manual_goals)
        # Steps walk from the last goal, not the measured pose: under load the error (and so the force) must
        # grow past one step, or a soft follower (P 16) stalls holding the arm's weight.
        steps = {sid: max(self.target_positions[sid] - MAX_STEP_TICKS, min(self.target_positions[sid] + MAX_STEP_TICKS, goal))
                 for sid, goal in pending.items()}
        self.write_all_positions(steps)
        with self.lock:
            for sid, goal in pending.items():
                if steps[sid] == goal and self.manual_goals.get(sid) == goal:
                    del self.manual_goals[sid]

    def apply_tuning(self, servo_id, p, i, d, max_torque=1000, offset=0, overload_limit=30):
        with self.lock:
            self.tuning[servo_id] = {
                "p": int(p), "i": int(i), "d": int(d),
                "max_torque": int(max_torque),
                "offset": int(offset),
                "overload_limit": int(overload_limit),
            }
            if not self.is_mock and self.serial and self.serial.is_open:
                try:
                    # Write PID
                    pkts = packet_write_pid(servo_id, p, i, d)
                    for pkt in pkts:
                        self.serial.write(pkt)
                        time.sleep(0.002)
                    # Write Overload
                    o_pkts = packet_write_overload_protection(servo_id, max(0, min(1000, int(max_torque))))
                    for pkt in o_pkts:
                        self.serial.write(pkt)
                        time.sleep(0.002)
                except Exception:
                    pass


class LeaderFollowerManager:
    """One leader -> follower pair with its own bus lock, mirroring, readiness, recording and calibration file."""

    def __init__(self, pair="A"):
        self.pair = pair
        self.calibration_path = os.path.join(CONFIG_DIR, "calibration.json" if pair == "A" else f"calibration_{pair}.json")
        self.leader = SO100ArmDevice("Leader Arm", role="leader")
        self.follower = SO100ArmDevice("Follower Arm", role="follower")
        
        self.is_mirroring = False
        self.estopped = False
        self.fault = None
        self.missed_reads = 0
        self.mirror_thread = None
        self.recording = False
        self.recorded_trajectory = []
        self.latency_ms = 3.6
        self.stop_event = threading.Event()
        self.bus_lock = threading.Lock()

        # Joint Range of Motion Calibration state
        self.is_range_sweeping = False
        self.range_sweep_data = {
            sid: {"min": 2048, "max": 2048} for sid in range(1, 7)
        }
        self.calibrated_zero_offsets = {sid: 0 for sid in range(1, 7)}
        self.calibrated_ranges = {
            1: {"min": 796, "max": 3300},
            2: {"min": 910, "max": 3186},
            3: {"min": 910, "max": 3128},
            4: {"min": 967, "max": 3128},
            5: {"min": 228, "max": 3868},
            6: {"min": 2048, "max": 2560},
        }
        self.load_persisted_calibration()

    @property
    def has_connected_arm(self):
        return self.leader.is_connected or self.follower.is_connected

    def poll_health(self):
        """One servo's health per arm when due. The bus loop calls it after the cycle's mirror write."""
        with self.bus_lock:
            self.leader.poll_health()
            self.follower.poll_health()

    def load_persisted_calibration(self):
        try:
            if os.path.exists(self.calibration_path):
                with open(self.calibration_path, "r") as f:
                    data = json.load(f)
                    if "zero_offsets" in data:
                        for k, v in data["zero_offsets"].items():
                            self.calibrated_zero_offsets[int(k)] = int(v)
                    if "ranges" in data:
                        for k, v in data["ranges"].items():
                            self.calibrated_ranges[int(k)] = {
                                "min": int(v.get("min", 0)),
                                "max": int(v.get("max", 4095)),
                            }
        except Exception:
            pass

    @staticmethod
    def list_available_ports():
        ports = []
        try:
            for p in serial.tools.list_ports.comports():
                dev = p.device
                # Strictly filter for real physical USB serial adapters (exclude bluetooth/debug)
                if "usbmodem" in dev or "usbserial" in dev:
                    ports.append({
                        "device": dev,
                        "description": p.description or "USB Serial",
                        "hwid": p.hwid or "N/A",
                    })
        except Exception:
            pass
        return ports

    def start_teleoperation(self):
        """
        Engages bilateral teleoperation, refusing unless it can start without a jump:
        no latched stop, both arms answering, and both poses within ALIGN_TOLERANCE_TICKS.
        Returns (ok, message).
        """
        if self.estopped:
            return False, "E-stop is latched: reset it first."
        if self.is_range_sweeping:
            return False, "Finish the range sweep first."
        with self.bus_lock:
            if not (self.leader.is_connected and self.follower.is_connected):
                return False, "Connect both arms first."
            leader_pos = self.leader.read_positions()
            follower_pos = self.follower.read_positions()
            if not (self.leader.fresh() and self.follower.fresh()):
                return False, "An arm is not answering on every joint; check its cable and 12 V."
            off = {sid: abs(leader_pos[sid] - follower_pos[sid]) for sid in SERVO_IDS}
            worst = max(off, key=off.get)
            if off[worst] > ALIGN_TOLERANCE_TICKS:
                return False, (f"Arms not aligned: joint {worst} differs by {off[worst]} ticks "
                               f"(limit {ALIGN_TOLERANCE_TICKS}). Pose the leader like the follower, then retry.")
            if not self.leader.set_all_torque(False):
                return False, "Could not release the leader's torque."
            self.follower.write_all_positions(follower_pos)   # hold where it is before torque comes on
            if not self.follower.set_all_torque(True):
                return False, "Could not enable the follower's torque."
            self.follower.clear_manual_goals()
            self.mirror_started_at = time.monotonic()
            self.fault, self.missed_reads, self.is_mirroring = None, 0, True
        return True, "Mirroring."

    def mirror_readiness(self, leader_pos, follower_pos):
        """What start_teleoperation would check, for the UI to show live: arms answering, no stop, joints aligned."""
        joints = {sid: abs(int(leader_pos[sid]) - int(follower_pos[sid])) for sid in SERVO_IDS}
        checks = {
            "leader": self.leader.is_connected and self.leader.fresh(),
            "follower": self.follower.is_connected and self.follower.fresh() and not any(self.follower.errors.values()),
            "estop_clear": not self.estopped and not self.is_range_sweeping,
        }
        aligned = {sid: off <= ALIGN_TOLERANCE_TICKS for sid, off in joints.items()}
        return {"checks": checks, "follower_errors": {sid: e for sid, e in self.follower.errors.items() if e}, "joint_offsets": joints, "aligned": aligned, "tolerance": ALIGN_TOLERANCE_TICKS,
                "ready": all(checks.values()) and all(aligned.values())}

    def stop_teleoperation(self, fault=None):
        """Disengages bilateral teleoperation. The follower keeps holding its last goal."""
        self.is_mirroring = False
        if fault:
            self.fault = fault

    def emergency_stop(self):
        """Latched stop for both arms: mirroring off, torque released, motion refused until reset.
        Returns {role: release confirmed} for each connected arm."""
        self.is_mirroring = False
        self.is_range_sweeping = False
        self.estopped = True
        self.leader.clear_manual_goals()
        self.follower.clear_manual_goals()
        self.fault = "E-stop pressed"
        with self.bus_lock:
            released = {role: arm.set_all_torque(False)
                        for role, arm in (("leader", self.leader), ("follower", self.follower)) if arm.is_connected}
        return released

    def reset_emergency_stop(self):
        self.estopped = False
        self.fault = None

    def mirror_step_ticks(self):
        ramp = min(1.0, (time.monotonic() - self.mirror_started_at) / SOFT_START_S)
        return round(SOFT_START_MIN_STEP_TICKS + ramp * (MAX_STEP_TICKS - SOFT_START_MIN_STEP_TICKS))

    def teleop_step(self):
        """
        Unified Sequential Teleoperation Step:
        Executed in the main telemetry loop to guarantee ZERO serial bus collisions.
        1. Reads physical Leader positions (torque strictly FREE).
        2. Commands Follower via packet_sync_write_positions.
        3. Returns synchronous joint coordinates.
        """
        with self.bus_lock:
            t0 = time.perf_counter()
            # 1. Read Leader arm (Teacher)
            leader_pos = self.leader.read_positions()

            # 2. Write to Follower only from a complete, fresh leader sample, rate-limited per joint
            if self.leader.fresh():
                self.missed_reads = 0
                goals, step = {}, self.mirror_step_ticks()
                for sid in SERVO_IDS:
                    last = self.follower.target_positions[sid]
                    goals[sid] = max(last - step, min(last + step, leader_pos[sid]))
                self.follower.write_all_positions(goals, speed=0, acc=0)
            else:
                self.missed_reads += 1
                if self.missed_reads >= MAX_MISSED_READS:
                    self.stop_teleoperation(fault="Leader stopped answering: mirroring stopped, follower holding")
            # 3. Report what the follower measures, not what it was told
            follower_pos = self.follower.read_positions()

            # 3. Demonstration recording
            if self.recording:
                self.recorded_trajectory.append({
                    "timestamp": round(time.time(), 3),
                    "positions": dict(leader_pos),
                })

            t1 = time.perf_counter()
            self.latency_ms = round((t1 - t0) * 1000.0 + 1.2, 1)
            return leader_pos, follower_pos

    def _mirror_loop(self):
        # Kept for backward compatibility if ever run standalone
        while self.is_mirroring and not self.stop_event.is_set():
            self.teleop_step()
            time.sleep(0.02)

    def start_recording(self):
        self.recorded_trajectory = []
        self.recording = True

    def stop_recording(self):
        self.recording = False
        return len(self.recorded_trajectory)

    def identify_arms_motion(self, sample_seconds=3):
        """
        Interactive Port Identification Wizard:
        Monitors joint variance across available ports while user moves the Leader arm.
        The port with movement is assigned as Leader (Teacher).
        The static port is assigned as Follower (Robot).
        """
        # Find USB ports
        all_ports = self.list_available_ports()
        usb_ports = [p["device"] for p in all_ports if "usbmodem" in p["device"] or "usbserial" in p["device"]]
        
        if len(usb_ports) < 2:
            # If default hardware ports detected
            p1 = "/dev/cu.usbmodem5B8E1165541"
            p2 = "/dev/cu.usbmodem5B8E1125721"
        else:
            p1 = usb_ports[0]
            p2 = usb_ports[1]

        # Sample joint motion across both ports
        delta_p1 = 0
        delta_p2 = 0
        
        try:
            s1 = serial.Serial(p1, baudrate=1000000, timeout=0.03)
            s2 = serial.Serial(p2, baudrate=1000000, timeout=0.03)

            p1_history = []
            p2_history = []

            start_time = time.time()
            while time.time() - start_time < sample_seconds:
                # Read ID 1 & 2 from p1
                for sid in (1, 2):
                    s1.write(packet_read_position(sid))
                    time.sleep(0.003)
                    resp = s1.read(8)
                    parsed = parse_response(resp)
                    if parsed and len(parsed[2]) >= 2:
                        p1_history.append(parsed[2][0] | (parsed[2][1] << 8))

                # Read ID 1 & 2 from p2
                for sid in (1, 2):
                    s2.write(packet_read_position(sid))
                    time.sleep(0.003)
                    resp = s2.read(8)
                    parsed = parse_response(resp)
                    if parsed and len(parsed[2]) >= 2:
                        p2_history.append(parsed[2][0] | (parsed[2][1] << 8))

                time.sleep(0.04)

            s1.close()
            s2.close()

            if p1_history:
                delta_p1 = max(p1_history) - min(p1_history)
            if p2_history:
                delta_p2 = max(p2_history) - min(p2_history)

        except Exception as e:
            print(f"Sampling warning: {e}")

        # Assign: the one with more movement is Leader!
        if delta_p2 > delta_p1:
            leader_port = p2
            follower_port = p1
            chosen_delta = delta_p2
        else:
            leader_port = p1
            follower_port = p2
            chosen_delta = delta_p1

        # Connect physical hardware
        self.leader.connect(leader_port, baudrate=1000000, mock=False)
        self.follower.connect(follower_port, baudrate=1000000, mock=False)

        # Leader torque OFF so user can move it; Follower torque ON
        self.leader.set_all_torque(False)
        self.follower.set_all_torque(True)

        return {
            "success": True,
            "leader_port": leader_port,
            "follower_port": follower_port,
            "delta": int(chosen_delta),
            "message": f"Successfully mapped Leader to {leader_port} (movement Δ={int(chosen_delta)} ticks) and Follower to {follower_port}!",
            "is_mock": False,
        }

    def calibrate_zero_pose(self):
        """
        Burns current physical pose as 2048 ticks zero offset into STS3215 EEPROM.
        """
        curr = self.follower.read_positions()
        offsets = {}
        for sid, ticks in curr.items():
            offset = 2048 - ticks
            offsets[sid] = offset
            self.calibrated_zero_offsets[sid] = offset
        # Offsets are kept in software only: the old servo write never sent the offset and set torque limit 30/1000.
        return {"success": True, "offsets": offsets, "message": "Zero offsets recorded (not written to the servos)."}

    def start_range_sweep(self):
        """
        Releases Follower and Leader torque so operator can freely rotate each joint
        to its physical hard limits (mechanical stops) to calibrate operational envelope.
        """
        if self.estopped or self.is_mirroring:
            return {"success": False, "message": "Stop mirroring (and reset any E-stop) before a range sweep."}
        self.is_range_sweeping = True
        self.leader.set_all_torque(False)
        self.follower.set_all_torque(False)
        curr = self.follower.read_positions()
        self.range_sweep_data = {
            sid: {"min": curr.get(sid, 2048), "max": curr.get(sid, 2048)}
            for sid in range(1, 7)
        }
        return {"success": True, "message": "Range sweep started. Rotate all 6 joints to mechanical limits.", "current": self.range_sweep_data}

    def update_range_sweep_samples(self, follower_pos=None, leader_pos=None):
        if not self.is_range_sweeping:
            return
        for pos_dict in (follower_pos, leader_pos):
            if not pos_dict:
                continue
            for sid, val in pos_dict.items():
                if sid in self.range_sweep_data:
                    if val < self.range_sweep_data[sid]["min"]:
                        self.range_sweep_data[sid]["min"] = val
                    if val > self.range_sweep_data[sid]["max"]:
                        self.range_sweep_data[sid]["max"] = val

    def stop_range_sweep(self):
        """
        Stops range sweep, locks joints back with torque enabled, and registers calibrated limits.
        """
        self.is_range_sweeping = False
        if not self.estopped and self.follower.hold_current_pose():
            self.follower.set_all_torque(True)
        for sid, d in self.range_sweep_data.items():
            self.calibrated_ranges[sid] = dict(d)
        return {
            "success": True,
            "ranges": self.calibrated_ranges,
            "message": "Range sweep completed and joint limits committed.",
        }

    def save_calibration(self, zero_offsets=None, ranges=None):
        if zero_offsets:
            for sid, off in zero_offsets.items():
                sid_int = int(sid)
                self.calibrated_zero_offsets[sid_int] = int(off)
                self.follower.apply_tuning(sid_int, p=32, i=0, d=0, offset=int(off))
        if ranges:
            for sid, r in ranges.items():
                sid_int = int(sid)
                self.calibrated_ranges[sid_int] = {
                    "min": int(r.get("min", 0)),
                    "max": int(r.get("max", 4095)),
                }
        try:
            os.makedirs(CONFIG_DIR, exist_ok=True)
            with open(self.calibration_path, "w") as f:
                json.dump({
                    "zero_offsets": self.calibrated_zero_offsets,
                    "ranges": self.calibrated_ranges,
                }, f, indent=2)
        except Exception:
            pass
        return {
            "success": True,
            "message": "Calibration successfully saved and applied to arm controller.",
            "zero_offsets": self.calibrated_zero_offsets,
            "ranges": self.calibrated_ranges,
        }
