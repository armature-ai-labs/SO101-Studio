"""
Risk pinned: a goal past a servo's own Min/Max Angle Limit makes it report status 16 (angle error);
the real follower's gripper did this while mirroring. Goals written to an arm must stay inside the
limits each servo reports on connect. Run: .venv/bin/python -m pytest tests/test_angle_limits.py
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import hardware.arm_controller as arm_controller
from hardware.arm_controller import LeaderFollowerManager, SO100ArmDevice
from hardware.feetech_protocol import (
    ADDR_GOAL_POSITION,
    ADDR_MIN_ANGLE,
    ADDR_PRESENT_POSITION,
    ADDR_TORQUE_ENABLE,
    INST_READ,
    INST_SYNC_WRITE,
    INST_WRITE,
    calc_checksum,
)

GRIPPER_LIMITS = (1900, 2400)


class FakeServoBus:
    """Stands in for serial.Serial: answers READs like STS3215 servos and records every goal written."""

    def __init__(self, limits, positions):
        self.limits = limits          # {sid: (min, max)}
        self.positions = positions    # {sid: ticks}
        self.goals = []               # [(sid, ticks)] in write order
        self.torque = {}              # {sid: 0|1} as last written
        self.rx = bytearray()
        self.is_open = True

    def reply(self, sid, data):
        body = [sid, len(data) + 2, 0] + list(data)
        self.rx.extend(bytes([0xFF, 0xFF] + body + [calc_checksum(body)]))

    def write(self, pkt):
        sid, inst, params = pkt[2], pkt[4], pkt[5:-1]
        if inst == INST_READ and params[0] == ADDR_MIN_ANGLE:
            low, high = self.limits[sid]
            self.reply(sid, [low & 0xFF, low >> 8, high & 0xFF, high >> 8])
        elif inst == INST_READ and params[0] == ADDR_PRESENT_POSITION:
            pos = self.positions[sid]
            self.reply(sid, [pos & 0xFF, pos >> 8])
        elif inst == INST_READ and params[0] == ADDR_TORQUE_ENABLE:
            self.reply(sid, [self.torque.get(sid, 0)])
        elif inst == INST_WRITE and params[0] == ADDR_TORQUE_ENABLE:
            self.torque[sid] = params[1]
        elif inst == INST_WRITE and params[0] == ADDR_GOAL_POSITION:
            self.goals.append((sid, params[1] | (params[2] << 8)))
        elif inst == INST_SYNC_WRITE:
            data_len, entries = params[1], params[2:]
            for i in range(0, len(entries), data_len + 1):
                self.goals.append((entries[i], entries[i + 1] | (entries[i + 2] << 8)))
        return len(pkt)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        out, self.rx = bytes(self.rx[:n]), self.rx[n:]
        return out

    def reset_input_buffer(self):
        self.rx.clear()

    def close(self):
        self.is_open = False


def connect_fake(monkeypatch, role, limits, positions):
    bus = FakeServoBus(limits, positions)
    monkeypatch.setattr(arm_controller.serial, "Serial", lambda *a, **k: bus)
    arm = SO100ArmDevice(role, role=role)
    ok, msg = arm.connect("/dev/fake", mock=False)
    assert ok, msg
    return arm, bus


def follower_limits():
    limits = {sid: (0, 4095) for sid in range(1, 7)}
    limits[6] = GRIPPER_LIMITS
    return limits


def test_connect_reads_each_servos_angle_limits(monkeypatch):
    arm, _ = connect_fake(monkeypatch, "follower", follower_limits(), dict.fromkeys(range(1, 7), 2048))
    assert arm.angle_limits[6] == GRIPPER_LIMITS
    assert arm.angle_limits[1] == (0, 4095)


def test_goals_are_clamped_into_the_servos_own_limits(monkeypatch):
    arm, bus = connect_fake(monkeypatch, "follower", follower_limits(), dict.fromkeys(range(1, 7), 2048))
    arm.write_all_positions({6: 2600, 1: 3000})
    arm.write_position(6, 1500)
    assert dict(bus.goals[:2]) == {6: GRIPPER_LIMITS[1], 1: 3000}
    assert bus.goals[2] == (6, GRIPPER_LIMITS[0])


def test_mirroring_never_commands_the_follower_past_its_limit(monkeypatch):
    mgr = LeaderFollowerManager()
    follower, bus = connect_fake(monkeypatch, "follower", follower_limits(), dict.fromkeys(range(1, 7), 2048) | {6: 2350})
    mgr.follower = follower
    mgr.leader.connect("MOCK", mock=True)
    mgr.leader.write_all_positions(dict.fromkeys(range(1, 7), 2048) | {6: 2350})
    ok, msg = mgr.start_teleoperation()
    assert ok, msg
    mgr.mirror_started_at -= arm_controller.SOFT_START_S   # past the soft start, so 10 cycles reach the limit
    mgr.leader.write_position(6, 2550)   # leader gripper opens wider than the follower's Max Angle Limit
    for _ in range(10):
        mgr.teleop_step()
    gripper_goals = [ticks for sid, ticks in bus.goals if sid == 6]
    assert max(gripper_goals) == GRIPPER_LIMITS[1]


def test_multi_turn_servo_keeps_full_range(monkeypatch):
    limits = follower_limits() | {6: (0, 0)}   # Min = Max = 0: multi-turn mode, no position limit
    arm, _ = connect_fake(monkeypatch, "follower", limits, dict.fromkeys(range(1, 7), 2048))
    assert arm.angle_limits[6] == (0, 4095)


def test_mock_arm_uses_full_range():
    arm = SO100ArmDevice("mock")
    arm.connect("MOCK", mock=True)
    arm.write_position(6, 4095)
    assert arm.angle_limits == dict.fromkeys(range(1, 7), (0, 4095))
    assert arm.positions[6] == 4095
