"""Each connected arm as a live ROS 2 MCAP, written under the lab's data folder and streamed to Brewric.

Opt-in: server.py builds StudioStreams only when BREWRIC_URL is set. The writer and sender are the lab
recorder's (BREWRIC_RECORDER_DIR). The file is the source of truth and the Sender thread reads it back by
byte offset, so a Brewric outage only delays the stream; the 30 Hz loop never waits on the network."""

import logging
import math
import os
import sys
import threading
import time

from mujoco_env.so100_env import ticks_to_deg

LAB_DIR = os.path.expanduser("~/Personal/brewric-research/lab")
RECORDER_DIR = os.environ.get("BREWRIC_RECORDER_DIR", os.path.join(LAB_DIR, "recorder"))
sys.path.append(RECORDER_DIR)
import msgdefs  # noqa: E402  (the recorder's ros2msg schemas)
from stream import McapOut, Sender, Sink  # noqa: E402

log = logging.getLogger(__name__)

MCAP_DIR = os.environ.get("STUDIO_MCAP_DIR", os.path.join(LAB_DIR, "data", "studio-mcap"))
SITE_ID = "armature-lab"
FLEET = "so101-lab"
MODEL_VERSION = "studio-teleop@1"
SIDE_OF_PAIR = {"A": "right", "B": "left"}   # the operator's right pair is internal pair A
ROLES = ("leader", "follower")
JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
JOINT_UNITS = "degrees from the servo centre (2048 ticks = 0, 4096 ticks per turn)"
HEALTH_PERIOD_S = 0.5
HEALTH_FIELDS = ("temperature_c", "voltage_v", "load_pct", "current_a")
FINISH_TIMEOUT_S = 30
QUIET_PAIR = {"mirroring": False, "estopped": False, "fault": None, "ready": None}   # a new stream reports what differs from it
MOCK_SUFFIX = "-mock"   # mock arms stream under their own robot ids, so test data never mixes with the real arms'


def robot_id(pair, role, mock=False):
    return f"arm-so101-{SIDE_OF_PAIR[pair]}-{role}" + (MOCK_SUFFIX if mock else "")


def joint_msg(ticks):
    return {"name": JOINT_NAMES, "position": [ticks_to_deg(ticks[sid]) for sid in sorted(ticks)], "velocity": [], "effort": []}


class ArmStream:
    """One arm's MCAP file and Brewric session: from connect to disconnect, or for one lab block.

    block: None, or {"id", "model_version", "resource"} from studio_blocks; a block session is named the way
    the lab recorder names its sessions (site/robot/block-HHMMSS)."""

    def __init__(self, url, pair, role, mock=False, block=None):
        self.robot = robot_id(pair, role, mock)
        self.mock = mock
        started = time.time()
        if block:
            stamp = time.strftime("%H%M%S", time.localtime(started))
            self.session = f"{SITE_ID}/{self.robot}/{block['id']}-{stamp}"
            self.path = os.path.join(MCAP_DIR, f"{block['id']}-{self.robot}-{stamp}.mcap")
        else:
            stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(started)) + f"-{int(started * 1000) % 1000:03d}"
            self.session = f"{SITE_ID}/{self.robot}/studio-{stamp}"   # a reused session id would append to a finished stream
            self.path = os.path.join(MCAP_DIR, f"{self.robot}-{stamp}.mcap")
        self.uri = f"file://{self.session}.mcap"
        resource = {"robot.id": self.robot, "robot.type": "arm", "robot.model": "so101", "robot.fleet": FLEET,
                    "robot.role": role, "arm.side": SIDE_OF_PAIR[pair], "site.id": SITE_ID,
                    "recording.uri": self.uri, "model.version": block["model_version"] if block else MODEL_VERSION,
                    "opal.version": "0.1", "joint.units": JOINT_UNITS, **(block["resource"] if block else {})}
        self.sink = Sink(self.path)
        self.out = McapOut(self.sink, resource)
        self.sender = Sender(self.sink, url, self.session)
        self.sender.start()
        self.health_due = 0.0
        log.info("streaming %s to %s as %s", self.path, url, self.session)

    def frame(self, t_ns, positions, commands, health):
        self.out.cdr("/joint_states", t_ns, joint_msg(positions))
        if commands:
            self.out.cdr("/joint_commands", t_ns, joint_msg(commands))
        now = time.monotonic()
        if now >= self.health_due:
            self.health_due = now + HEALTH_PERIOD_S
            self._health(t_ns, health)
        self.out.flush_chunk()

    def _health(self, t_ns, health):
        nan = float("nan")
        cols = {k: [nan if not health.get(sid) or health[sid][k] is None else float(health[sid][k]) for sid in sorted(health)]
                for k in HEALTH_FIELDS}
        if all(math.isnan(v) for col in cols.values() for v in col):
            return
        self.out.cdr("/servo_state", t_ns, {"name": JOINT_NAMES, **cols})
        pad = lambda xs: (xs + [nan] * msgdefs.MOTOR_SLOTS)[:msgdefs.MOTOR_SLOTS]
        self.out.cdr("/motor_state", t_ns, {"temperature_c": pad(cols["temperature_c"]), "current_a": pad(cols["current_a"]),
                                             "fault_flags": 0})

    def event(self, t_ns, name, severity, message, attributes):
        self.out.json("/opal/events", t_ns, {"name": name, "t_ns": t_ns, "severity": severity, "message": message,
                                             "attributes": attributes})

    def finish(self):
        """Closes the file and sends the rest. Blocks on the network: run it off the event loop."""
        self.out.finish()
        delivered = self.sender.finish(timeout_s=FINISH_TIMEOUT_S)
        self.sink.close()
        if delivered:
            log.info("finished %s (%d bytes, all in Brewric)", self.path, self.sink.n)
            return
        log.warning("Brewric has %d of %d bytes of %s (%s); upload it: curl -T %s %s/v1/recordings/%s-upload",
                    self.sender.acked, self.sink.n, self.session, self.sender.last_error, self.path, self.sender.base, self.session)


class StudioStreams:
    """Starts a stream when an arm connects, finishes it when the arm disconnects, and turns pair state
    changes (mirroring, E-stop, faults, readiness) into OPAL events on that pair's streams."""

    def __init__(self, url):
        self.url = url.rstrip("/")
        self.streams = {}    # (pair, role) -> ArmStream
        self.last = {}       # pair -> state the last cycle saw
        self.blocks = {}     # pair -> the lab block its streams belong to (see ArmStream)
        self.on_block_lost = None   # called with (pair, follower stream) before a block's follower stream closes
        self.closing = []
        os.makedirs(MCAP_DIR, exist_ok=True)

    def follower(self, pair):
        return self.streams.get((pair, "follower"))

    def start_block(self, pair, block):
        """Restarts the pair's open streams as block sessions; returns the follower's stream."""
        self.blocks[pair] = block
        self._restart(pair)
        return self.follower(pair)

    def end_block(self, pair):
        """Closes the block's sessions; the arms that are still connected go on in fresh plain sessions."""
        self.blocks.pop(pair, None)
        self._restart(pair)

    def _restart(self, pair):
        for key in [k for k in self.streams if k[0] == pair]:
            old = self.streams.pop(key)
            self._open(key, old.mock)
            self._finish_in_background(old)

    def _open(self, key, mock):
        pair, role = key
        try:
            self.streams[key] = ArmStream(self.url, pair, role, mock, self.blocks.get(pair))
        except OSError:
            log.exception("could not open an MCAP for %s", robot_id(pair, role, mock))

    def record(self, t_ns, pair, mgr, telemetry):
        """One loop cycle of one pair: cheap file writes only. The network is the Sender threads'."""
        for role in ROLES:
            self._sync_connection(pair, role, telemetry[role])
        arms = {role: s for (p, role), s in self.streams.items() if p == pair}
        if not arms:
            self.last.pop(pair, None)
            return
        commands = dict(mgr.follower.target_positions) if telemetry["mirroring"] else None
        for role, s in arms.items():
            arm = telemetry[role]
            s.frame(t_ns, arm["positions"], commands if role == "follower" else None, arm["health"])
        self._events(t_ns, pair, telemetry, arms.values())

    def _sync_connection(self, pair, role, arm):
        key = (pair, role)
        if arm["connected"] and key not in self.streams:
            self._open(key, arm["is_mock"])
            return
        if arm["connected"] or key not in self.streams:
            return
        stream = self.streams.pop(key)
        block_lost = role == "follower" and self.blocks.pop(pair, None) is not None
        if block_lost and self.on_block_lost:
            self.on_block_lost(pair, stream)   # before the file closes, so the block's last attempts reach it
        self._finish_in_background(stream)
        if block_lost:
            self._restart(pair)

    def _finish_in_background(self, stream):
        worker = threading.Thread(target=stream.finish, name=f"finish {stream.robot}", daemon=True)
        worker.start()
        self.closing = [w for w in self.closing if w.is_alive()] + [worker]

    def _events(self, t_ns, pair, t, streams):
        readiness = t["readiness"]
        failing = tuple(sorted(name for name, ok in readiness["checks"].items() if not ok))
        state = {"mirroring": t["mirroring"], "estopped": t["estopped"], "fault": t["fault"], "ready": (readiness["ready"], failing)}
        before = self.last.get(pair, QUIET_PAIR)
        self.last[pair] = state
        side = {"arm.side": SIDE_OF_PAIR[pair]}
        emitted = []
        if state["estopped"] != before["estopped"]:
            emitted.append(("hardware.estop", "critical", "E-stop pressed", {**side, "failure.class": "hardware.estop"})
                           if state["estopped"] else ("hardware.estop_reset", "info", "E-stop reset", side))
        if state["mirroring"] != before["mirroring"]:
            emitted.append(("teleop.mirroring_started", "info", "Mirroring started", side) if state["mirroring"] else
                           ("teleop.mirroring_stopped", "info", "Mirroring stopped", side))
        if state["fault"] and state["fault"] != before["fault"] and not state["estopped"]:
            emitted.append(("teleop.fault", "error", state["fault"], side))
        if state["ready"] != before["ready"]:
            misaligned = ",".join(str(sid) for sid, ok in readiness["aligned"].items() if not ok)
            servo_errors = ",".join(f"{sid}:{err}" for sid, err in readiness["follower_errors"].items())
            emitted.append(("teleop.readiness", "info", "Ready to mirror" if readiness["ready"] else "Not ready to mirror",
                            {**side, "ready": readiness["ready"], "failing": ",".join(failing),
                             "misaligned_joints": misaligned, "servo_errors": servo_errors}))
        for name, severity, message, attributes in emitted:
            for s in streams:
                s.event(t_ns, name, severity, message, attributes)

    def close(self):
        """Finishes every stream and waits for the senders. Blocks: run it off the event loop."""
        self.blocks.clear()
        for key in list(self.streams):
            self._finish_in_background(self.streams.pop(key))
        for worker in self.closing:
            worker.join()   # bounded: Sender.finish gives up after its own timeouts
