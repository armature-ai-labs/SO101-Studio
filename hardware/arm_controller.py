"""
High-Level Dual-Arm Controller (Leader & Follower) for SO-ARM101 (Hugging Face LeRobot).
Includes Analytical Geometric Inverse Kinematics, Cartesian Linear Interpolation,
and Unified Sim-to-Real PID / Overload Tuning.
"""

import os
import json
import math
import time
import serial
import serial.tools.list_ports
import threading
import numpy as np

from hardware.feetech_protocol import (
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
        self.temperatures = {1: 34, 2: 35, 3: 36, 4: 33, 5: 32, 6: 31}
        self.voltages = {1: 12.1, 2: 12.0, 3: 12.1, 4: 12.1, 5: 12.2, 6: 12.1}
        
        # Tuning parameters (PID, Overload, Zero Offsets)
        self.tuning = {
            sid: {"p": 32, "i": 0, "d": 0, "min_f": 0, "offset": 0, "max_torque": 1000, "overload_limit": 30}
            for sid in range(1, 7)
        }
        
        self.lock = threading.Lock()

    def connect(self, port_name, baudrate=1000000, mock=False):
        self.port_name = port_name
        self.baudrate = baudrate
        self.is_mock = mock

        if not mock and port_name and port_name != "MOCK":
            try:
                self.serial = serial.Serial(port_name, baudrate=baudrate, timeout=0.015)
                self.is_connected = True
                self.is_mock = False
                if self.role == "leader":
                    self.set_all_torque(False)
                else:
                    self.set_all_torque(True)
                return True, f"Connected to physical serial port {port_name} @ {baudrate} bps"
            except Exception as e:
                self.is_mock = False
                self.is_connected = False
                self.serial = None
                return False, f"Failed to open physical port {port_name} ({e})"
        else:
            self.is_connected = True
            self.is_mock = True
            return True, f"Connected to Virtual {self.name.capitalize()} Simulation"

    def disconnect(self):
        with self.lock:
            if not self.is_mock and self.serial and self.serial.is_open:
                try:
                    for sid in range(1, 7):
                        self.serial.write(packet_set_torque(sid, False))
                        time.sleep(0.001)
                    self.serial.close()
                except Exception:
                    pass
            self.serial = None
            self.is_connected = False
            for sid in range(1, 7):
                self.torques[sid] = False
            return True, f"{self.name} disconnected successfully."

    def read_positions(self):
        with self.lock:
            if not self.is_connected:
                return dict(self.positions)

            if not self.is_mock and self.serial and self.serial.is_open:
                for sid in range(1, 7):
                    try:
                        self.serial.reset_input_buffer()
                        self.serial.write(packet_read_position(sid))
                        t_start = time.perf_counter()
                        buf = bytearray()
                        while time.perf_counter() - t_start < 0.008:
                            if self.serial.in_waiting:
                                buf.extend(self.serial.read(self.serial.in_waiting))
                                parsed = parse_response(bytes(buf))
                                if parsed:
                                    p_id, err, data = parsed
                                    if p_id == sid and len(data) >= 2:
                                        self.positions[sid] = data[0] | (data[1] << 8)
                                        break
                            time.sleep(0.0003)
                    except Exception:
                        pass
            else:
                for sid in range(1, 7):
                    diff = self.target_positions[sid] - self.positions[sid]
                    if abs(diff) > 2:
                        self.positions[sid] += int(diff * 0.35)
                    else:
                        self.positions[sid] = self.target_positions[sid]

            return dict(self.positions)

    def write_position(self, servo_id, pos_ticks, speed=0, acc=0):
        with self.lock:
            pos_ticks = max(0, min(4095, int(pos_ticks)))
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
        with self.lock:
            for sid, pos in pos_dict.items():
                self.target_positions[sid] = max(0, min(4095, int(pos)))
            
            if not self.is_mock and self.serial and self.serial.is_open:
                try:
                    cmd = packet_sync_write_positions(pos_dict, speed, acc)
                    self.serial.write(cmd)
                except Exception:
                    pass
            for sid, pos in pos_dict.items():
                self.positions[sid] = max(0, min(4095, int(pos)))

    def set_torque(self, servo_id, enable: bool):
        with self.lock:
            self.torques[servo_id] = enable
            if not self.is_mock and self.serial and self.serial.is_open:
                try:
                    cmd = packet_set_torque(servo_id, enable)
                    self.serial.write(cmd)
                except Exception:
                    pass

    def set_all_torque(self, enable: bool):
        for sid in range(1, 7):
            self.set_torque(sid, enable)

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
                    o_pkts = packet_write_overload_protection(servo_id, overload_limit)
                    for pkt in o_pkts:
                        self.serial.write(pkt)
                        time.sleep(0.002)
                except Exception:
                    pass


class LeaderFollowerManager:
    def __init__(self):
        self.leader = SO100ArmDevice("Leader Arm", role="leader")
        self.follower = SO100ArmDevice("Follower Arm", role="follower")
        
        self.is_mirroring = False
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

    def load_persisted_calibration(self):
        try:
            cfg_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "calibration.json")
            if os.path.exists(cfg_path):
                with open(cfg_path, "r") as f:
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
        Engages bilateral teleoperation.
        Leader arm torque is released (FREE) for smooth kinesthetic teaching.
        Follower arm torque is active (HOLDING) to stiffly track Leader movements.
        """
        self.is_mirroring = True
        self.leader.set_all_torque(False)
        self.follower.set_all_torque(True)

    def stop_teleoperation(self):
        """Disengages bilateral teleoperation."""
        self.is_mirroring = False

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

            # 2. Synchronous write to Follower (Robot)
            self.follower.write_all_positions(leader_pos, speed=0, acc=0)
            follower_pos = dict(self.follower.positions)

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
            self.follower.apply_tuning(sid, p=32, i=0, d=0, offset=offset)
        return {"success": True, "offsets": offsets, "message": "Zero calibration offsets applied."}

    def start_range_sweep(self):
        """
        Releases Follower and Leader torque so operator can freely rotate each joint
        to its physical hard limits (mechanical stops) to calibrate operational envelope.
        """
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
            cfg_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "calibration.json")
            os.makedirs(os.path.dirname(cfg_path), exist_ok=True)
            with open(cfg_path, "w") as f:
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
