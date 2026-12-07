"""
Risk pinned: with SO101_HOST=0.0.0.0 anyone on the LAN reaches the server. They may watch (page, telemetry)
but must never move, connect, stop or stiffen an arm; only a loopback peer on a local page controls.
Run: PYTHONPATH=.:.venv/lib/python3.12/site-packages uvx --python 3.12 pytest tests/test_lan_view_only.py
"""

import asyncio
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

import server

LAN_PEER = "192.168.1.50"
LOCAL_PAGE = {"Origin": "http://localhost:8080"}
FAR_GOAL_TICKS = 3000
SETTLE_S = 0.2
OPERATOR_LOSS_MARGIN_S = 0.5


def run_client(peer, scenario):
    """Runs scenario(client) against the real app, every request arriving from TCP peer `peer`."""
    app = server.init_app()

    @web.middleware
    async def from_peer(request, handler):
        return await handler(request.clone(remote=peer))

    app.middlewares.insert(0, from_peer)

    async def main():
        async with TestClient(TestServer(app)) as client:
            return await scenario(client)

    return asyncio.run(main())


async def first_telemetry(ws):
    msg = await ws.receive(timeout=2)
    return json.loads(msg.data)


def test_lan_peer_sees_page_and_telemetry_but_has_no_control():
    async def scenario(client):
        page = await client.get("/")
        session = await (await client.get("/api/session")).json()
        async with client.ws_connect("/ws/telemetry", headers={"Origin": f"http://{LAN_PEER}:8080"}) as ws:
            telemetry = await first_telemetry(ws)
        return page.status, session, telemetry

    status, session, telemetry = run_client(LAN_PEER, scenario)
    assert status == 200
    assert session == {"control": False}
    assert telemetry["type"] == "telemetry" and set(telemetry["pairs"]) == {"A", "B"}


def test_lan_peer_post_is_refused_with_json():
    async def scenario(client):
        res = await client.post("/api/connect", json={"pair": "A", "arm": "follower", "port": "MOCK"}, headers=LOCAL_PAGE)
        return res.status, await res.json()

    status, body = run_client(LAN_PEER, scenario)
    assert status == 403
    assert body["success"] is False and "View only" in body["message"]
    assert not server.pairs["A"].follower.is_connected


def test_lan_peer_websocket_commands_are_dropped():
    follower = server.pairs["A"].follower
    follower.connect("MOCK", mock=True)

    async def scenario(client):
        async with client.ws_connect("/ws/telemetry", headers=LOCAL_PAGE) as ws:
            await ws.send_json({"action": "set_joint", "pair": "A", "target": "follower", "id": 1, "ticks": FAR_GOAL_TICKS})
            await ws.send_json({"action": "estop"})
            await asyncio.sleep(SETTLE_S)

    try:
        run_client(LAN_PEER, scenario)
        assert follower.manual_goals == {}
        assert not server.any_estopped()
    finally:
        follower.disconnect()


def test_lan_viewer_does_not_count_as_the_operator():
    mgr = server.pairs["A"]
    mgr.leader.connect("MOCK", mock=True)
    mgr.follower.connect("MOCK", mock=True)
    ok, msg = mgr.start_teleoperation()
    assert ok, msg

    async def scenario(client):
        async with client.ws_connect("/ws/telemetry", headers=LOCAL_PAGE):
            await asyncio.sleep(server.OPERATOR_LOSS_S + OPERATOR_LOSS_MARGIN_S)

    try:
        run_client(LAN_PEER, scenario)
        assert not mgr.is_mirroring
        assert mgr.fault.startswith("Control page closed")
    finally:
        mgr.stop_teleoperation()
        mgr.fault = None
        mgr.leader.disconnect()
        mgr.follower.disconnect()


def test_local_operator_still_controls():
    follower = server.pairs["A"].follower

    async def scenario(client):
        session = await (await client.get("/api/session", headers=LOCAL_PAGE)).json()
        res = await client.post("/api/connect", json={"pair": "A", "arm": "follower", "port": "MOCK"}, headers=LOCAL_PAGE)
        async with client.ws_connect("/ws/telemetry", headers=LOCAL_PAGE) as ws:
            await ws.send_json({"action": "set_joint", "pair": "A", "target": "follower", "id": 1, "ticks": FAR_GOAL_TICKS})
            await asyncio.sleep(SETTLE_S)
            goals = dict(follower.manual_goals)
        return session, (await res.json())["success"], goals

    try:
        session, connected, goals = run_client("127.0.0.1", scenario)
        assert session == {"control": True}
        assert connected
        assert goals.get(1) == FAR_GOAL_TICKS   # ~16 capped cycles to reach it, so still queued after SETTLE_S
    finally:
        follower.disconnect()


def test_local_page_from_another_site_is_still_refused():
    async def scenario(client):
        res = await client.post("/api/estop", headers={"Origin": "https://evil.example"})
        return res.status

    assert run_client("127.0.0.1", scenario) == 403
    assert not server.any_estopped()
