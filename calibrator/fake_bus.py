"""
A pretend SO-101 arm on the wire, for CALIBRATOR_FAKE=1 and the parity test. It replaces only the three SDK objects
HiwonderMotorsBus talks to (port handler, packet handler, sync reader), so every LeRobot bus method above them runs
unchanged: sign encoding, homing maths, byte splitting. Each servo is a register file plus a physical encoder; a
hand is simulated by ScriptedMotion.
"""

import logging
import time
from dataclasses import dataclass

from lerobot.motors.encoding_utils import decode_sign_magnitude, encode_sign_magnitude
from lerobot.motors.hiwonder import MODEL_CONTROL_TABLE, MODEL_ENCODING_TABLE, MODEL_NUMBER_TABLE, MODEL_RESOLUTION
from lerobot.motors.hiwonder.hiwonder_sdk import COMM_SUCCESS

from calibrator.session import MIDDLE_POSE_TICKS

log = logging.getLogger("calibrator.fake")

MODEL = "hx30hm"   # SOFollowerConfig / SOLeaderConfig default motor_model in the Hiwonder fork
CONTROL = MODEL_CONTROL_TABLE[MODEL]
SIGN_BITS = MODEL_ENCODING_TABLE[MODEL]
TICKS_PER_TURN = MODEL_RESOLUTION[MODEL]
REGISTER_BYTES = 256
SERVO_IDS = range(1, 7)
WRIST_ROLL_ID = 5
PRESENT_POSITION_ADDR = CONTROL["Present_Position"][0]
HOMING_OFFSET_ADDR = CONTROL["Homing_Offset"][0]
NO_ERROR = 0

REST_TICKS = {1: 2048, 2: 820, 3: 3130, 4: 2840, 5: 2048, 6: 1650}   # Studio's PARKED_REST_TICKS
# The pretend arm's last calibration on its servos: homing offset and Min/Max_Position_Limit per servo id.
SEED_HOMING = {1: 12, 2: -40, 3: 25, 4: -8, 5: 0, 6: 30}
SEED_LIMITS = {1: (900, 3200), 2: (780, 3300), 3: (850, 3150), 4: (900, 3200), 5: (0, 4095), 6: (1650, 2900)}
SWEEP_MARGIN_TICKS = 30   # the simulated hand stops this short of each hard stop
SYNC_READ_S = 0.002       # one 6-servo sync read at 1 Mbps; also lets the server's event loop run between reads


@dataclass
class ServoSeed:
    homing_offset: int
    range_min: int
    range_max: int


def seed_servos():
    return {sid: ServoSeed(SEED_HOMING[sid], *SEED_LIMITS[sid]) for sid in SERVO_IDS}


class ScriptedMotion:
    """Where each servo's encoder is, as a person would move the arm: from rest toward the middle pose until
    LeRobot writes the homing offsets, then each joint but wrist roll through its range and back.
    `approach` and `segment` are in seconds, or in Present_Position sync reads when per_read is set (deterministic)."""

    def __init__(self, seeds, approach=6.0, segment=1.2, per_read=False):
        def actual(present):
            return {sid: present[sid] + seeds[sid].homing_offset for sid in SERVO_IDS}

        self.rest, self.middle = actual(REST_TICKS), actual(MIDDLE_POSE_TICKS)
        self.approach, self.segment, self.per_read = approach, segment, per_read
        self.waypoints = [self.middle]
        for sid in SERVO_IDS:
            if sid == WRIST_ROLL_ID:
                continue
            low, high = seeds[sid].range_min + SWEEP_MARGIN_TICKS, seeds[sid].range_max - SWEEP_MARGIN_TICKS
            for present in (low, high, MIDDLE_POSE_TICKS[sid]):
                pose = dict(self.waypoints[-1])
                pose[sid] = present + seeds[sid].homing_offset
                self.waypoints.append(pose)

    @property
    def sweep_length(self):
        return (len(self.waypoints) - 1) * self.segment

    def encoders(self, since_open, since_homed):
        if since_homed is None:
            return lerp(self.rest, self.middle, 1.0 if self.approach <= 0 else since_open / self.approach)
        step = min(since_homed / self.segment, len(self.waypoints) - 1)
        index = min(int(step), len(self.waypoints) - 2)
        return lerp(self.waypoints[index], self.waypoints[index + 1], step - index)


def lerp(a, b, t):
    t = max(0.0, min(1.0, t))
    return {sid: round(a[sid] + (b[sid] - a[sid]) * t) for sid in a}


class FakeServoArm:
    """Six servos' register files. Present_Position = (encoder - Homing_Offset) mod one turn, as on the STS3215.
    `writes` logs every (id, address, bytes) LeRobot sent, in order."""

    def __init__(self, seeds, motion):
        self.motion = motion
        self.registers = {sid: bytearray(REGISTER_BYTES) for sid in SERVO_IDS}
        self.writes = []
        for sid, seed in seeds.items():
            self.poke(sid, "Homing_Offset", seed.homing_offset)
            self.poke(sid, "Min_Position_Limit", seed.range_min)
            self.poke(sid, "Max_Position_Limit", seed.range_max)
        self.on_open()

    def poke(self, sid, name, value):
        addr, length = CONTROL[name]
        encoded = encode_sign_magnitude(value, SIGN_BITS[name]) if name in SIGN_BITS else value
        self.registers[sid][addr:addr + length] = encoded.to_bytes(length, "little")

    def on_open(self):
        self.opened_at = time.monotonic()
        self.homed_at = None
        self.position_reads_since_homed = 0
        self.homing_writes = dict.fromkeys(SERVO_IDS, 0)

    @property
    def homed(self):
        """set_half_turn_homings writes each Homing_Offset twice (reset to 0, then the offset)."""
        return all(count >= 2 for count in self.homing_writes.values())

    @property
    def sweep_done(self):
        progress = self.since_homed()
        return progress is not None and progress >= self.motion.sweep_length

    def since_homed(self):
        if self.homed_at is None:
            return None
        return self.position_reads_since_homed if self.motion.per_read else time.monotonic() - self.homed_at

    def write(self, sid, addr, data):
        self.registers[sid][addr:addr + len(data)] = bytes(data)
        self.writes.append((sid, addr, bytes(data)))
        if addr == HOMING_OFFSET_ADDR:
            self.homing_writes[sid] += 1
            if self.homed and self.homed_at is None:
                self.homed_at = time.monotonic()

    def read(self, sid, addr, length):
        if addr == PRESENT_POSITION_ADDR:
            return self.present_position(sid)
        return int.from_bytes(self.registers[sid][addr:addr + length], "little")

    def present_position(self, sid):
        encoder = self.motion.encoders(time.monotonic() - self.opened_at, self.since_homed())[sid]
        homing = decode_sign_magnitude(self.read(sid, HOMING_OFFSET_ADDR, 2), SIGN_BITS["Homing_Offset"])
        return (encoder - homing) % TICKS_PER_TURN

    def on_position_sync_read(self):
        if self.homed_at is not None:
            self.position_reads_since_homed += 1


class FakePortHandler:
    def __init__(self, arm, port_name):
        self.arm, self.port_name = arm, port_name
        self.is_open = self.is_using = False
        self.baudrate = 1_000_000

    def openPort(self):  # noqa: N802 - SDK names
        self.is_open = True
        self.arm.on_open()
        log.info("Fake port %s opened", self.port_name)
        return True

    def closePort(self):  # noqa: N802
        self.is_open = False
        log.info("Fake port %s closed", self.port_name)

    def clearPort(self):  # noqa: N802
        pass

    def setPacketTimeoutMillis(self, msec):  # noqa: N802
        pass

    def setPacketTimeout(self, packet_length):  # noqa: N802
        pass

    def getBaudRate(self):  # noqa: N802
        return self.baudrate

    def setBaudRate(self, baudrate):  # noqa: N802
        self.baudrate = baudrate
        return True


class FakePacketHandler:
    def __init__(self, arm):
        self.arm = arm

    def ping(self, id_):
        return [], COMM_SUCCESS, NO_ERROR

    def read1ByteData(self, id_, address):  # noqa: N802
        return self.arm.read(id_, address, 1), COMM_SUCCESS, NO_ERROR

    def read2ByteData(self, id_, address):  # noqa: N802
        return self.arm.read(id_, address, 2), COMM_SUCCESS, NO_ERROR

    def read4ByteData(self, id_, address):  # noqa: N802
        return self.arm.read(id_, address, 4), COMM_SUCCESS, NO_ERROR

    def writeReadData(self, id_, address, length, data):  # noqa: N802
        self.arm.write(id_, address, data[:length])
        return COMM_SUCCESS, NO_ERROR

    def getTxRxResult(self, result):  # noqa: N802
        return f"fake bus result {result}"

    def getRxPacketError(self, error):  # noqa: N802
        return f"fake servo error {error}"


class FakeGroupSyncRead:
    def __init__(self, arm):
        self.arm = arm
        self.start_address = self.data_length = 0
        self.ids, self.values = [], {}

    def clearParam(self):  # noqa: N802
        self.ids = []

    def addParam(self, id_):  # noqa: N802
        self.ids.append(id_)
        return True

    def txRxPacket(self):  # noqa: N802
        time.sleep(SYNC_READ_S)
        if self.start_address == PRESENT_POSITION_ADDR:
            self.arm.on_position_sync_read()
        self.values = {id_: self.arm.read(id_, self.start_address, self.data_length) for id_ in self.ids}
        return COMM_SUCCESS

    def getData(self, id_, address, data_length):  # noqa: N802
        return self.values[id_]


def install(bus, arm):
    """Point a LeRobot HiwonderMotorsBus at the pretend arm instead of its serial port."""
    expected_model = MODEL_NUMBER_TABLE[MODEL]
    if any(bus.model_number_table[m.model] != expected_model for m in bus.motors.values()):
        raise ValueError(f"The fake arm only speaks {MODEL}")
    bus.port_handler = FakePortHandler(arm, bus.port)
    bus.packet_handler = FakePacketHandler(arm)
    bus.sync_reader = FakeGroupSyncRead(arm)
