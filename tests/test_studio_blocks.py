"""
Risk pinned: Studio's blocks must leave the same evidence the lab recorder does, or review_block.py and Brewric's
incident detection misread the day. Keys become the recorder's spans in the follower's stream, faults stay on disk,
sessions and CSV rows match, a lost follower still keeps its attempts, and only this computer may send frames.
Run: PYTHONPATH=.:.venv/lib/python3.12/site-packages uvx --python 3.12 --with pyyaml pytest tests/test_studio_blocks.py
"""

import asyncio
import csv
import json
import os
import struct
import sys
import tempfile
import time

TMP = tempfile.mkdtemp(prefix="studio-blocks-")
os.environ["STUDIO_MCAP_DIR"] = os.path.join(TMP, "studio-mcap")
os.environ["STUDIO_LAB_DATA_DIR"] = TMP
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

from brewric_stream import StudioStreams
from studio_blocks import Blocks

LOCAL_PAGE = {"Origin": "http://localhost:8095"}
UNDO_WAIT_S = 3.2          # scoring.UNDO_WINDOW_S plus a margin
JOINTS = {sid: 2048 for sid in range(1, 7)}
JPEG = b"\xff\xd8fake-jpeg\xff\xd9"


def arm(connected, mock=True):
    return {"connected": connected, "is_mock": mock, "positions": JOINTS, "health": {}}


def telemetry(follower=True):
    return {"leader": arm(True), "follower": arm(follower), "mirroring": False, "estopped": False, "fault": None,
            "readiness": {"ready": False, "checks": {}, "aligned": {}, "follower_errors": {}}}


def read_mcap(path):
    with open(path, "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        meta = {m.name: dict(m.metadata) for m in reader.iter_metadata()}
        f.seek(0)
        msgs = [(ch.topic, msg, decoded) for _, ch, msg, decoded in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages(
            topics=["/camera/scene/compressed"])]
        f.seek(0)
        json_msgs = [(ch.topic, json.loads(m.data)) for _, ch, m in make_reader(f).iter_messages(topics=["/opal/spans", "/opal/events", "/sync/marks"])]
    return meta, msgs, json_msgs


def csv_rows(name, block, col=0):
    path = os.path.join(TMP, name)
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return [r for r in csv.reader(f) if r and r[col] == block]


async def accept_stream(request):
    await request.read()
    return web.Response(text="ok")


def run(scenario, peer=None):
    async def main():
        brewric = web.Application()
        brewric.router.add_post("/v1/mcap/stream", accept_stream)
        async with TestServer(brewric) as fake_brewric:
            streams = StudioStreams(str(fake_brewric.make_url("")))
            local = lambda request: (peer or request.remote) in ("127.0.0.1", "::1")
            blocks = Blocks(lambda: streams, local)
            app = web.Application()
            blocks.mount(app)
            async with TestClient(TestServer(app)) as client:
                cycle = lambda follower=True: streams.record(time.time_ns(), "A", None, telemetry(follower))
                cycle()
                result = await scenario(client, blocks, streams, cycle)
            await asyncio.to_thread(streams.close)
            return result
    return asyncio.run(main())


def test_keys_become_recorder_spans_and_rows_and_faults_stay_on_disk():
    async def scenario(client, blocks, streams, cycle):
        r = await client.post("/api/blocks/start", json={"pair": "A", "block": "run-014", "operator": "A"}, headers=LOCAL_PAGE)
        started = (await r.json())["block"]
        for key in ("s", "1", "3", "f", "u", "4", "0", "f", "n"):
            r = await client.post("/api/blocks/key", json={"pair": "A", "key": key}, headers=LOCAL_PAGE)
            assert (await r.json())["success"], key
            cycle()
        await asyncio.sleep(UNDO_WAIT_S)
        blocks.tick()
        state = (await (await client.get("/api/blocks")).json())["running"]["A"]
        path = streams.follower("A").path
        await client.post("/api/blocks/end", json={"pair": "A"}, headers=LOCAL_PAGE)
        return started, state, path

    started, state, path = run(scenario)
    block = started["block"]
    assert block == "mock-run-014-right"
    assert started["session"].startswith(f"armature-lab/arm-so101-right-follower-mock/{block}-")
    assert state["attempts"] == 3 and state["last"] == "#2 intervention"

    meta, _, msgs = read_mcap(path)
    resource = meta["opal.resource"]
    assert (resource["task.card"], resource["operator"], resource["model.version"]) == ("T8-jenga", "A", "teleop-a@1")
    spans = [m for t, m in msgs if t == "/opal/spans"]
    assert [(s["attributes"]["attempt"], s["status"], s["attributes"].get("failure.class")) for s in spans] == \
           [(0, "ok", None), (1, "failed", "grasp.slip"), (2, "failed", "intervention")]
    first = spans[0]
    assert first["name"] == "task.jenga" and first["attributes"]["label.source"] == "human"
    assert first["attributes"]["task.card"] == "T8-jenga" and first["attributes"]["item.class"] == "jenga_block"
    assert first["recording"]["uri"] == f"file://{started['session']}.mcap"
    assert spans[2]["attributes"]["intervention"] == "human.operator"
    assert sum(t == "/sync/marks" for t, _ in msgs) == 1
    assert not any("fault" in json.dumps(m).lower() for _, m in msgs)   # the answer key never reaches Brewric

    run_row = csv_rows("runs.csv", block)[-1]
    assert run_row[2:6] == ["T8-jenga", "teleop", "teleop-a@1", "A"] and run_row[-1] == started["session"]
    assert [(r[4], r[5], r[7]) for r in csv_rows("scores.csv", block, 1)] == \
           [("ok", "", "human"), ("failed", "grasp.slip", "human"), ("failed", "intervention", "human")]
    assert [r[2] for r in csv_rows("faults.csv", block)] == ["start", "end"]
    assert len(csv_rows("sync.csv", block)) == 1 and len(csv_rows("anomalies.csv", block)) == 1


def test_lost_follower_ends_the_block_and_keeps_its_attempts():
    async def scenario(client, blocks, streams, cycle):
        r = await client.post("/api/blocks/start", json={"pair": "A", "block": "run-015"}, headers=LOCAL_PAGE)
        block = (await r.json())["block"]
        path = streams.follower("A").path
        await client.post("/api/blocks/key", json={"pair": "A", "key": "2"}, headers=LOCAL_PAGE)
        cycle(follower=False)
        state = await (await client.get("/api/blocks")).json()
        return block, path, state, streams.streams.get(("A", "leader"))

    block, path, state, leader = run(scenario)
    assert "A" not in state["running"] and state["ended"]["A"]["reason"] == "ended: the follower disconnected"
    assert "/studio-" in leader.session   # the leader went back to a plain session
    _, _, msgs = read_mcap(path)
    assert [(m["name"], m["attributes"]["failure.class"]) for t, m in msgs if t == "/opal/spans"] == \
           [("task.stack", "grasp.miss"), ("mission.pyramid", "grasp.miss")]   # a failed cup ends the pyramid
    assert block["block"] in {r[1] for r in csv_rows("scores.csv", block["block"], 1)}


def test_camera_frames_reach_the_follower_stream_from_this_computer_only():
    async def scenario(client, blocks, streams, cycle):
        await client.post("/api/blocks/start", json={"pair": "A", "block": "run-014"}, headers=LOCAL_PAGE)
        path = streams.follower("A").path
        captured_ms = time.time() * 1000
        async with client.ws_connect("/ws/blocks/camera?camera=scene", headers=LOCAL_PAGE) as ws:
            await ws.send_bytes(struct.pack(">d", captured_ms) + JPEG)
            await ws.send_bytes(struct.pack(">d", captured_ms + 100) + JPEG)
        await asyncio.sleep(0.1)
        await client.post("/api/blocks/end", json={"pair": "A"}, headers=LOCAL_PAGE)
        return path, int(captured_ms * 1e6)

    path, captured_ns = run(scenario)
    _, frames, _ = read_mcap(path)
    assert [(topic, decoded.format, bytes(decoded.data)) for topic, _, decoded in frames] == [("/camera/scene/compressed", "jpeg", JPEG)] * 2
    assert abs(frames[0][1].log_time - captured_ns) < 1_000_000   # stamped with the browser's capture time

    async def from_lan(client, blocks, streams, cycle):
        r = await client.get("/ws/blocks/camera?camera=scene", headers={**LOCAL_PAGE, "Connection": "Upgrade", "Upgrade": "websocket"})
        return r.status

    assert run(from_lan, peer="192.168.1.50") == 403


def test_wrist_frames_reach_only_the_left_follower():
    async def scenario(client, blocks, streams, cycle):
        await client.post("/api/blocks/start", json={"pair": "A", "block": "run-014"}, headers=LOCAL_PAGE)
        async with client.ws_connect("/ws/blocks/camera?camera=wrist", headers=LOCAL_PAGE) as ws:
            await ws.send_bytes(struct.pack(">d", time.time() * 1000) + JPEG)
        await asyncio.sleep(0.1)
        return (await (await client.get("/api/blocks")).json())["running"]["A"]["frames"]

    assert run(scenario) == {}   # pair A is the right pair: no wrist camera there
