"""Lab blocks in Studio: the lab recorder's plan, scoring keys and answer key, for hand-driven (teleop) blocks.

A block runs on one arm pair. Starting it restarts that pair's Brewric streams as block sessions
(site/robot/block-HHMMSS, as the recorder names them) and hands the follower's MCAP to the recorder's
Scorer, so attempts become the same spans, and runs.csv, scores.csv, faults.csv, anomalies.csv and
sync.csv get the same rows, as recorder.py writes. review_block.py therefore reads Studio blocks as is.
While a block runs, the operator's browser sends camera frames here; they go into the follower's stream
on the recorder's camera topics. Needs BREWRIC_URL (the streams); everything is the local operator's only."""

import asyncio
import csv
import logging
import os
import struct
import time
from dataclasses import dataclass, field

import yaml
from aiohttp import WSMsgType, web

from brewric_stream import FLEET, RECORDER_DIR, SIDE_OF_PAIR   # also puts the lab recorder on sys.path
from recorder import deploy_event
from scoring import Scorer

log = logging.getLogger("so101.blocks")

DATA_DIR = os.path.abspath(os.environ.get("STUDIO_LAB_DATA_DIR", os.path.join(RECORDER_DIR, "..", "data")))  # recorder's --out
MOCK_PREFIX = "mock-"
TELEOP_MODE = "teleop"
TELEOP_SPEED = 1.0                 # runs.csv's replay-speed column; the recorder writes 1.0 for a person
DEFAULT_FAULT = "unnamed fault"    # the recorder's --fault default
OPERATOR_MAX_CHARS = 32
TICK_PERIOD_S = 0.1                # how often attempts past their undo window are written
CAMERA_PAIRS = {"scene": ("A", "B"), "wrist": ("B",)}   # camera -> pairs whose follower stream records it; the wrist camera is on the left follower
CAMERA_NAMES = tuple(CAMERA_PAIRS)
FRAME_HEADER = struct.Struct(">d")   # capture time, ms since the epoch, then the JPEG bytes
MAX_FRAME_BYTES = 2 << 20
CLOCK_SKEW_MAX_S = 5.0             # a capture time further off than this is replaced by the arrival time
RECORDER_MESSAGES = {"u": ("undone: press the right key", "nothing to undo"), "n": "anomaly marked: one line in notes.md at the break",
                     "s": "sync mark", " ": "attempt clock restarted"}


@dataclass
class RunningBlock:
    pair: str
    block_id: str
    plan: dict
    stream: object          # the follower's ArmStream
    scorer: Scorer
    started_s: float
    last: str = ""
    cameras: dict = field(default_factory=dict)   # camera name -> topic in the follower's MCAP
    frames: dict = field(default_factory=dict)    # camera name -> frames written


class Blocks:
    """Owns the running blocks (at most one per pair) and their HTTP routes."""

    def __init__(self, get_streams, may_control, data_dir=DATA_DIR, recorder_dir=RECORDER_DIR):
        self.get_streams, self.may_control, self.data_dir = get_streams, may_control, data_dir
        with open(os.path.join(recorder_dir, "plan.yaml")) as f:
            plan = yaml.safe_load(f)
        with open(os.path.join(recorder_dir, "tasks.yaml")) as f:
            self.cards = yaml.safe_load(f)
        self.defaults = plan.get("defaults", {})
        self.plan = {b["block"]: b for b in plan["blocks"] if b.get("mode") == TELEOP_MODE}
        self.running = {}     # pair -> RunningBlock
        self.ended = {}       # pair -> the last block that ended, for the page to report
        self.camera_sockets = set()
        self.ticker = None

    def mount(self, app):
        app.router.add_get("/api/blocks", self.api_state)
        app.router.add_post("/api/blocks/start", self.api_start)
        app.router.add_post("/api/blocks/end", self.api_end)
        app.router.add_post("/api/blocks/key", self.api_key)
        app.router.add_get("/ws/blocks/camera", self.camera_socket)
        app.on_startup.append(self._start_ticking)
        app.on_shutdown.append(self._shutdown)   # before on_cleanup closes the streams

    # ---------------------------------------------------------------- lifecycle
    def start(self, pair, plan_id, operator):
        streams = self.get_streams()
        if streams is None:
            raise BlockError("Brewric streaming is off: start Studio with BREWRIC_URL set to run blocks.")
        if pair in self.running:
            raise BlockError(f"{self.running[pair].block_id} is still running on the {SIDE_OF_PAIR[pair]} pair.")
        plan = self.plan.get(plan_id)
        if plan is None:
            raise BlockError(f"{plan_id} is not a teleop block in plan.yaml.")
        follower = streams.follower(pair)
        if follower is None:
            raise BlockError(f"Connect the {SIDE_OF_PAIR[pair]} follower first.")
        block_id = self._unique_block_id((MOCK_PREFIX if follower.mock else "") + f"{plan_id}-{SIDE_OF_PAIR[pair]}")
        task, version = plan["task"], plan["model_version"]
        operator = (operator or self.defaults.get("operator", "")).strip()[:OPERATOR_MAX_CHARS]
        follower = streams.start_block(pair, {"id": block_id, "model_version": version,
                                              "resource": {"task.card": task, "operator": operator}})
        if follower is None:
            raise BlockError("The follower's MCAP could not be opened: see the server log.")
        streams.on_block_lost = self._follower_lost
        t0 = time.time_ns()
        state_dir = os.path.join(self.data_dir, "studio-state", follower.robot)   # one model-version memory per arm
        os.makedirs(state_dir, exist_ok=True)
        deploy_event(follower.out, t0, version, state_dir, follower.robot)
        base = {"model.version": version, "operator": operator, "robot.fleet": FLEET, "control.mode": TELEOP_MODE}
        fault = plan.get("fault", DEFAULT_FAULT)
        scorer = Scorer(follower.out, {**self.cards[task], "id": task}, block_id, t0, follower.uri, base, self.data_dir, fault)
        with open(os.path.join(self.data_dir, "runs.csv"), "a", newline="") as f:
            csv.writer(f).writerow([block_id, time.strftime("%Y-%m-%d %H:%M:%S"), task, TELEOP_MODE, version, operator, fault,
                                    ",".join(plan.get("teach", [])), TELEOP_SPEED, follower.session])
        self.running[pair] = RunningBlock(pair, block_id, plan, follower, scorer, time.time())
        log.info("block %s started on pair %s as %s", block_id, pair, follower.session)
        return self.running[pair]

    def end(self, pair, reason="ended"):
        block = self._close(pair, reason)
        streams = self.get_streams()
        if streams is not None and streams.follower(pair) is block.stream:
            streams.end_block(pair)
        return block

    def _close(self, pair, reason):
        """Writes the block's remaining attempts and closes its CSVs; the streams are the caller's."""
        block = self.running.pop(pair, None)
        if block is None:
            raise BlockError(f"No block is running on the {SIDE_OF_PAIR[pair]} pair.")
        block.scorer.close()
        self.ended[pair] = {"block": block.block_id, "reason": reason, "attempts": block.scorer.n, "at_ms": int(time.time() * 1000)}
        log.info("block %s on pair %s %s: %d attempts (%d failed), frames %s", block.block_id, pair, reason,
                 block.scorer.n, block.scorer.failed, block.frames or "none")
        return block

    def _follower_lost(self, pair, stream):
        block = self.running.get(pair)
        if block is not None and block.stream is stream:
            self._close(pair, "ended: the follower disconnected")

    def _unique_block_id(self, base):
        """A block that runs again gets -2, -3, ...: review_block.py reads one run per block id."""
        path = os.path.join(self.data_dir, "runs.csv")
        taken = set()
        if os.path.exists(path):
            with open(path, newline="") as f:
                taken = {row[0] for row in csv.reader(f) if row}
        if base not in taken:
            return base
        n = 2
        while f"{base}-{n}" in taken:
            n += 1
        return f"{base}-{n}"

    async def _start_ticking(self, app):
        self.ticker = asyncio.create_task(self._tick_forever())

    async def _tick_forever(self):
        while True:
            await asyncio.sleep(TICK_PERIOD_S)
            try:
                self.tick()
            except Exception:
                log.exception("block tick failed")

    def tick(self):
        streams = self.get_streams()
        for pair, block in list(self.running.items()):
            if streams is None or streams.follower(pair) is not block.stream:
                self._close(pair, "ended: Brewric streaming stopped")
                continue
            block.scorer.tick()

    async def _shutdown(self, app):
        """Writes the open blocks' last attempts; on_cleanup then closes the streams. Open sockets would hold up exit."""
        if self.ticker:
            self.ticker.cancel()
        for pair in list(self.running):
            self._close(pair, "ended: Studio shut down")
        await asyncio.gather(*(ws.close() for ws in list(self.camera_sockets)), return_exceptions=True)

    # ---------------------------------------------------------------- keys
    def key(self, pair, key):
        block = self.running.get(pair)
        if block is None:
            raise BlockError(f"No block is running on the {SIDE_OF_PAIR[pair]} pair.")
        scorer = block.scorer
        if key in scorer.keys:
            attempt, label = scorer.manual(key)
            block.last = f"#{attempt} {label}"
            return block.last, "good" if label == "ok" else "bad"
        if key == "u":
            done, nothing = RECORDER_MESSAGES["u"]
            undone = scorer.undo()
            if undone:
                block.last = "undone"
            return (done, "warn") if undone else (nothing, "")
        if key == "f":
            return scorer.toggle_fault(), "warn"
        if key == "n":
            scorer.anomaly()
        elif key == "s":
            scorer.sync_mark()
        elif key == " ":
            scorer.restart_clock()
        else:
            raise BlockError(f"{key!r} is not a key of this block.")
        return RECORDER_MESSAGES[key], ""

    # ---------------------------------------------------------------- cameras
    def camera_frame(self, name, data):
        if len(data) <= FRAME_HEADER.size:
            return
        (captured_ms,) = FRAME_HEADER.unpack_from(data)
        now_ns = time.time_ns()
        t_ns = int(captured_ms * 1e6)
        if abs(t_ns - now_ns) > CLOCK_SKEW_MAX_S * 1e9:
            t_ns = now_ns
        jpeg = bytes(data[FRAME_HEADER.size:])
        for block in self.running.values():   # the recorder's convention: a camera goes in its robot's own stream
            if block.pair not in CAMERA_PAIRS[name]:
                continue
            topic = block.cameras.get(name) or block.cameras.setdefault(name, block.stream.out.add_camera(name))
            block.stream.out.cdr(topic, t_ns, {"format": "jpeg", "data": jpeg})
            block.frames[name] = block.frames.get(name, 0) + 1

    # ---------------------------------------------------------------- HTTP
    def state(self):
        return {
            "streaming": self.get_streams() is not None,
            "operator": self.defaults.get("operator", ""),
            "plan": [{"block": b["block"], "title": b["title"], "task": b["task"], "teach": bool(b.get("teach"))}
                     for b in self.plan.values()],
            "running": {pair: self._describe(b) for pair, b in self.running.items()},
            "ended": self.ended,
        }

    @staticmethod
    def _describe(b):
        return {"block": b.block_id, "plan_block": b.plan["block"], "title": b.plan["title"], "task": b.plan["task"],
                "session": b.stream.session, "started_ms": int(b.started_s * 1000), "attempts": b.scorer.n,
                "ok": b.scorer.ok, "failed": b.scorer.failed, "last": b.last, "fault_on": b.scorer.fault_on,
                "keys": {k: v or "ok" for k, v in b.scorer.keys.items()}, "frames": b.frames}

    async def api_state(self, request):
        return web.json_response(self.state())

    async def api_start(self, request):
        data = await request.json()
        try:
            block = self.start(pair_of(data), str(data.get("block", "")), str(data.get("operator", "")))
        except BlockError as e:
            return web.json_response({"success": False, "message": str(e)}, status=409)
        return web.json_response({"success": True, "block": self._describe(block)})

    async def api_end(self, request):
        data = await request.json()
        try:
            block = self.end(pair_of(data))
        except BlockError as e:
            return web.json_response({"success": False, "message": str(e)}, status=409)
        return web.json_response({"success": True, "message": f"{block.block_id} ended: {block.scorer.n} attempts"})

    async def api_key(self, request):
        data = await request.json()
        try:
            message, tone = self.key(pair_of(data), str(data.get("key", "")))
        except BlockError as e:
            return web.json_response({"success": False, "message": str(e)}, status=409)
        return web.json_response({"success": True, "message": message, "tone": tone})

    async def camera_socket(self, request):
        if not self.may_control(request):
            raise web.HTTPForbidden(text="Camera frames are accepted only from this computer's pages.")
        name = request.query.get("camera")
        if name not in CAMERA_NAMES:
            raise web.HTTPBadRequest(text=f"Unknown camera {name!r}: use {' or '.join(CAMERA_NAMES)}.")
        ws = web.WebSocketResponse(max_msg_size=MAX_FRAME_BYTES)
        await ws.prepare(request)
        self.camera_sockets.add(ws)
        try:
            async for msg in ws:
                if msg.type == WSMsgType.BINARY:
                    self.camera_frame(name, msg.data)
        finally:
            self.camera_sockets.discard(ws)
        return ws


class BlockError(Exception):
    """A block request that can't be carried out; the message is shown to the operator."""


def pair_of(data):
    pair = str(data.get("pair", "")).upper()
    if pair not in SIDE_OF_PAIR:
        raise web.HTTPBadRequest(text=f"Unknown arm pair {data.get('pair')!r}: use A or B.")
    return pair

