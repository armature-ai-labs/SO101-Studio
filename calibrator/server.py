"""
SO-101 calibrator: a guided web replacement for `lerobot-calibrate` on the four bench arms, on :8090.
It writes the same servo registers and the same ~/.cache/huggingface/lerobot/calibration JSON as the terminal
command (see session.py), and borrows Studio's 3D twin and styling straight from SO101-Studio/static.

    cd SO101-Studio && ~/Personal/brewric-research/lab/lerobot-venv/bin/python -m calibrator.server
    CALIBRATOR_FAKE=1 ... same command: pretend arms, a temporary calibration folder, Studio never contacted.

Control (every POST, and the start of a calibration) only from this Mac: loopback peer and a local page Origin.
LAN browsers may watch.
"""

import asyncio
import json
import logging
import os
import tempfile
from pathlib import Path

from aiohttp import WSMsgType, web

from calibrator.arms import load_arms
from calibrator.fk import Kinematics
from calibrator.rigs import FakeRig, RealRig, seed_previous_file
from calibrator.session import MIDDLE_POSE_TICKS, CalibrationSession, StepRefused

log = logging.getLogger("calibrator.server")

HERE = Path(__file__).resolve().parent
STUDIO_STATIC = HERE.parent / "static"
FAKE = os.environ.get("CALIBRATOR_FAKE") == "1"
HOST = os.environ.get("CALIBRATOR_HOST", "0.0.0.0")
PORT = int(os.environ.get("CALIBRATOR_PORT", "8090"))
BROADCAST_PERIOD_S = 1 / 15
FAKE_SEEDED_ROLE = "right_follower"   # fake mode: the one arm that starts with a calibration file
LOCAL_ORIGINS = ("http://localhost", "http://127.0.0.1", "http://[::1]")
LOOPBACK_PEERS = ("127.0.0.1", "::1", "::ffff:127.0.0.1")
VIEW_ONLY = "View only: calibration is controlled only on the Mac the arms are plugged into."


def is_local_origin(request):
    origin = request.headers.get("Origin")
    return origin is None or any(origin == o or origin.startswith(o + ":") for o in LOCAL_ORIGINS)


def may_control(request):
    """Same rule as Studio's server.may_control: the TCP peer is this Mac and the page is this Mac's."""
    return request.remote in LOOPBACK_PEERS and is_local_origin(request)


@web.middleware
async def local_control_only(request, handler):
    if request.method == "GET":
        return await handler(request)
    if not may_control(request):
        return web.json_response({"success": False, "message": VIEW_ONLY}, status=403)
    return await handler(request)


def arm_named(app, role):
    arm = load_arms(app["calibration_root"]).get(role)
    if arm is None:
        raise web.HTTPBadRequest(text=f"Unknown arm {role!r}.")
    return arm


async def step(handler):
    """A wizard step: 409 with the reason when it doesn't fit the current state."""
    try:
        await handler()
    except StepRefused as e:
        return web.json_response({"success": False, "message": str(e)}, status=409)
    return web.json_response({"success": True})


async def api_arms(request):
    app = request.app
    return web.json_response({
        "arms": [arm.to_json() for arm in load_arms(app["calibration_root"]).values()],
        "middle_ticks": MIDDLE_POSE_TICKS,
        "middle_transforms": app["middle_transforms"],
        "fake": FAKE,
        "control": may_control(request),
    })


async def api_start(request):
    body = await request.json()
    arm = arm_named(request.app, body.get("role"))
    session = request.app["session"]
    return await step(lambda: session.start(arm))


async def api_set_middle(request):
    return await step(request.app["session"].set_middle)


async def api_finish(request):
    return await step(request.app["session"].finish)


async def api_save(request):
    return await step(request.app["session"].save)


async def api_cancel(request):
    return await step(request.app["session"].cancel)


async def api_reconnect_studio(request):
    try:
        reply = await request.app["session"].reconnect_studio()
    except StepRefused as e:
        return web.json_response({"success": False, "message": str(e)}, status=409)
    return web.json_response({"success": reply.success, "message": reply.message})


async def websocket_handler(request):
    ws = web.WebSocketResponse()
    await ws.prepare(request)
    request.app["sockets"].add(ws)
    try:
        async for msg in ws:
            if msg.type == WSMsgType.ERROR:
                break
    finally:
        request.app["sockets"].discard(ws)
    return ws


async def broadcast_loop(app):
    while True:
        sockets = app["sockets"]
        if sockets:
            payload = json.dumps({"type": "state", **app["session"].snapshot()})
            await asyncio.gather(*(ws.send_str(payload) for ws in sockets), return_exceptions=True)
        await asyncio.sleep(BROADCAST_PERIOD_S)


async def index(request):
    return web.FileResponse(HERE / "static" / "index.html")


async def on_startup(app):
    kinematics = Kinematics()
    await kinematics.start()
    app["kinematics"] = kinematics
    app["middle_transforms"] = await kinematics.transforms({str(sid): ticks for sid, ticks in MIDDLE_POSE_TICKS.items()})
    if FAKE:
        seed_previous_file(load_arms(app["calibration_root"])[FAKE_SEEDED_ROLE], app["calibration_root"])
    app["session"] = CalibrationSession(FakeRig() if FAKE else RealRig(), kinematics, app["calibration_root"])
    app["broadcast"] = asyncio.create_task(broadcast_loop(app))
    log.info("Calibrator on http://%s:%s (%s); calibration files under %s", HOST, PORT,
             "FAKE arms" if FAKE else "real arms", app["calibration_root"] or "LeRobot's default folder")


async def on_cleanup(app):
    app["broadcast"].cancel()
    session = app["session"]
    if session.active and session.phase != "opening":
        await session.cancel()   # leaves the servos as Ctrl-C leaves lerobot-calibrate
    for ws in set(app["sockets"]):
        await ws.close()
    await app["kinematics"].stop()


def calibration_root():
    """Fake mode never touches ~/.cache: CALIBRATOR_CALIBRATION_DIR, else a fresh temporary folder."""
    override = os.environ.get("CALIBRATOR_CALIBRATION_DIR")
    if override:
        return Path(override)
    return Path(tempfile.mkdtemp(prefix="calibrator-fake-")) if FAKE else None


def init_app():
    app = web.Application(middlewares=[local_control_only])
    app["calibration_root"] = calibration_root()
    app["sockets"] = set()
    app.router.add_get("/", index)
    app.router.add_get("/ws", websocket_handler)
    app.router.add_get("/api/arms", api_arms)
    app.router.add_post("/api/start", api_start)
    app.router.add_post("/api/set_middle", api_set_middle)
    app.router.add_post("/api/finish", api_finish)
    app.router.add_post("/api/save", api_save)
    app.router.add_post("/api/cancel", api_cancel)
    app.router.add_post("/api/studio/reconnect", api_reconnect_studio)
    app.router.add_static("/calibrator/", HERE / "static")
    for folder in ("js", "css", "assets"):   # Studio's own files, served read-only so there is one source
        app.router.add_static(f"/{folder}/", STUDIO_STATIC / folder)
    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    return app


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
    logging.getLogger("aiohttp.access").setLevel(logging.WARNING)
    web.run_app(init_app(), host=HOST, port=PORT)
