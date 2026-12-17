"""
NexARM / SO-ARM101 Studio Web Server & MuJoCo Teleoperation Engine.
Combines ThinkRobotics SO-ARM101 hardware control (Feetech STS3215),
leader-follower teleoperation, analytical IK, and multi-task MuJoCo RL training.
"""

import os
import json
import asyncio
import contextlib
import logging
import time
from aiohttp import web, WSCloseCode, WSMsgType

import arm_assignment
from calibrator.studio_link import port_holders
from arm_assignment import same_device
from hardware.arm_controller import LeaderFollowerManager, solve_analytical_ik, forward_kinematics
from hardware.piper_can import list_can_ports
from hardware.piper_controller import PiperTeleopManager, SIM_LEADER_7DOF_PORT, SIM_PIPER_PORT
from mujoco_env.rl_pipeline import RLPipeline
from mujoco_env.so100_env import deg_to_ticks, ticks_to_deg, JOINT_CONFIGS

app_dir = os.path.dirname(os.path.abspath(__file__))
static_dir = os.path.join(app_dir, "static")

# Two independent leader->follower pairs. MuJoCo stays tied to pair A's follower; E-stop covers every pair.
pairs = {name: LeaderFollowerManager(name) for name in ("A", "B")}
piper_mgr = PiperTeleopManager()
active_profile = "so101"
VALID_PROFILES = ("so101", "piper_7dof")
rl_pipe = RLPipeline()
log = logging.getLogger("so101.server")
BREWRIC_URL = os.environ.get("BREWRIC_URL")   # set to stream every connected arm to Brewric as ROS 2 MCAP
AUTOCONNECT = os.environ.get("SO101_AUTOCONNECT") == "1"   # connect every assigned, plugged-in board at start (connecting never moves an arm)
if BREWRIC_URL:
    from brewric_stream import StudioStreams
    from studio_blocks import Blocks   # lab blocks need the streams
streams = None

connected_websockets = set()
control_websockets = set()   # the operator's sockets on this computer; viewers on the LAN are only in connected_websockets
OPERATOR_LOSS_S = 1.0     # mirroring stops when no browser has been connected for this long
LOOP_PERIOD_S = 1 / 30    # telemetry and teleop cadence
LOCAL_ORIGINS = ("http://localhost", "http://127.0.0.1", "http://[::1]")
LOOPBACK_PEERS = ("127.0.0.1", "::1", "::ffff:127.0.0.1")
VIEW_ONLY_MESSAGE = "View only: the arms can be controlled only on the computer they are plugged into."
identify_lock = asyncio.Lock()
identifying_ports = set()   # ports /api/identify has open read-only; /api/connect waits for it to finish


def pair_named(name):
    """The pair a request names; absent means A, so clients that predate pair B keep working."""
    key = str(name or "A").upper()
    if key not in pairs:
        raise web.HTTPBadRequest(text=f"Unknown arm pair {name!r}: use A or B.")
    return pairs[key]


def arm_of(mgr, role):
    return mgr.leader if role == "leader" else mgr.follower


def real_arm_on(port):
    """(pair, role, arm) when a real serial port is already open on an arm, else None. MOCK is never held."""
    for name, mgr in pairs.items():
        for role in ("leader", "follower"):
            arm = arm_of(mgr, role)
            if arm.is_connected and not arm.is_mock and arm.port_name and same_device(arm.port_name, port):
                return name, role, arm
    if (
        piper_mgr.leader.is_connected
        and not piper_mgr.leader.is_mock
        and piper_mgr.leader.port_name
        and same_device(piper_mgr.leader.port_name, port)
    ):
        return "piper", "leader_7dof", piper_mgr.leader
    return None


def port_holder(port):
    """'pair A follower' when a real serial port is already open on an arm, else None."""
    held = real_arm_on(port)
    if not held:
        return None
    if held[0] == "piper":
        return "Piper 7-DOF leader"
    return f"pair {held[0]} {held[1]}"


def emergency_stop_all():
    """Global latch: every pair stops mirroring and releases torque on each connected arm."""
    released = {name: mgr.emergency_stop() for name, mgr in pairs.items()}
    released["piper"] = {"piper": piper_mgr.emergency_stop()}   # same {arm: released} shape as a pair
    return released


def any_estopped():
    return any(mgr.estopped for mgr in pairs.values()) or piper_mgr.estopped


async def json_body(request):
    return await request.json() if request.can_read_body else {}


def is_local_origin(request):
    """Browsers always send Origin on a WebSocket upgrade; refuse pages served from anywhere else."""
    origin = request.headers.get("Origin")
    return origin is None or any(origin == o or origin.startswith(o + ":") for o in LOCAL_ORIGINS)


def is_loopback_peer(request):
    return request.remote in LOOPBACK_PEERS


def may_control(request):
    """Control needs both: the TCP peer is this computer and the page is this computer's. A LAN peer only watches."""
    return is_loopback_peer(request) and is_local_origin(request)

# Arms start disconnected; user connects via UI 'Connect' button or 'Auto-Detect' wizard
print("[*] SO-ARM101 Studio Initialized. Waiting for user hardware connection...")

async def websocket_handler(request):
    control = may_control(request)
    if is_loopback_peer(request) and not control:
        raise web.HTTPForbidden(text="This page may only be controlled from this computer.")
    ws = web.WebSocketResponse()
    await ws.prepare(request)
    connected_websockets.add(ws)
    if control:
        control_websockets.add(ws)

    try:
        async for msg in ws:
            if not control:
                continue   # viewers' commands are dropped, E-stop included: the operator has the physical stop
            if msg.type == WSMsgType.TEXT:
                data = json.loads(msg.data)
                cmd = data.get("action")
                if cmd == "estop":
                    emergency_stop_all()
                    continue
                moves = cmd in ("set_joint", "sync_joints") or (cmd == "set_torque" and data.get("enable", True))
                if moves and any_estopped():
                    continue   # latched: nothing may move or stiffen an arm until the stop is reset
                try:
                    arm_mgr = pair_named(data.get("pair"))
                except web.HTTPBadRequest:
                    continue
                if moves and cmd != "set_torque" and arm_mgr.is_mirroring:
                    continue   # the leader drives the follower while mirroring
                # Manual goals are only queued here; the 30 Hz loop walks each joint toward them at a capped speed.
                if cmd == "set_joint":
                    target = data.get("target", "follower")
                    joint_id = int(data.get("id", 1))
                    ticks = int(data.get("ticks", 2048))
                    if target in ("follower", "both"):
                        arm_mgr.follower.set_manual_goal(joint_id, ticks)
                    if target in ("leader", "both"):
                        arm_mgr.leader.set_manual_goal(joint_id, ticks)
                elif cmd == "sync_joints":
                    target = data.get("target", "follower")
                    ticks_dict = {int(k): int(v) for k, v in data.get("positions", {}).items()}
                    if target in ("follower", "both"):
                        arm_mgr.follower.set_manual_goals(ticks_dict)
                    if target in ("leader", "both"):
                        arm_mgr.leader.set_manual_goals(ticks_dict)
                elif cmd == "set_torque":
                    which = data.get("arm", "follower")
                    arms = [arm_mgr.leader, arm_mgr.follower] if which == "both" else [arm_mgr.leader if which == "leader" else arm_mgr.follower]
                    servo_id = data.get("id")
                    enable = bool(data.get("enable", True))
                    for arm in arms:
                        if servo_id == "all":
                            arm.set_all_torque(enable)
                        else:
                            arm.set_torque(int(servo_id), enable)
            elif msg.type == WSMsgType.ERROR:
                pass
    finally:
        connected_websockets.discard(ws)
        control_websockets.discard(ws)
    return ws


def step_pair_bus(mgr):
    """One cycle of a pair's bus work: the teleop step while mirroring, else plain reads, then at most one
    servo-health read per arm (after the mirror write, so it never delays it). Runs in a worker thread."""
    if mgr.is_mirroring:
        poses = mgr.teleop_step()
    else:
        poses = mgr.leader.read_positions(), mgr.follower.read_positions()
        if not mgr.estopped:
            mgr.leader.step_manual_goals()
            mgr.follower.step_manual_goals()
    mgr.poll_health()
    return poses


def arm_telemetry(arm, positions, body_transforms=None):
    data = {
        "connected": arm.is_connected,
        "is_mock": arm.is_mock,
        "port": arm.port_name,
        "positions": positions,
        "torques": arm.torques,
        "health": arm.health,
    }
    if body_transforms is not None:
        data["body_transforms"] = body_transforms
    return data


def pair_telemetry(mgr, leader_pos, follower_pos, leader_transforms=None, follower_transforms=None):
    return {
        "leader": arm_telemetry(mgr.leader, leader_pos, leader_transforms),
        "follower": arm_telemetry(mgr.follower, follower_pos, follower_transforms),
        "calibration": {
            "is_sweeping": mgr.is_range_sweeping,
            "sweep_data": mgr.range_sweep_data,
            "zero_offsets": mgr.calibrated_zero_offsets,
            "ranges": mgr.calibrated_ranges,
        },
        "tuning": mgr.follower.tuning,
        "mirroring": mgr.is_mirroring,
        "readiness": mgr.mirror_readiness(leader_pos, follower_pos),
        "estopped": mgr.estopped,
        "fault": mgr.fault,
        "latency_ms": mgr.latency_ms,
        "recording": mgr.recording,
        "recorded_count": len(mgr.recorded_trajectory),
    }


def record_streams(t_ns, telemetry_by_pair):
    """Brewric streaming must never stop the arms: on an error it is switched off and the loop goes on."""
    global streams
    try:
        for name, telemetry in telemetry_by_pair.items():
            streams.record(t_ns, name, pairs[name], telemetry)
    except Exception:
        log.exception("Brewric streaming failed: switched off, the arms keep running")
        broken, streams = streams, None
        asyncio.get_running_loop().run_in_executor(None, broken.close)


async def broadcast_loop():
    """Streams telemetry at 30 Hz to all connected clients with synchronized serial bus handling."""
    loop = asyncio.get_event_loop()
    operator_seen = loop.time()
    next_tick = loop.time()
    while True:
        next_tick = max(next_tick + LOOP_PERIOD_S, loop.time())   # fixed cadence; an overrun cycle doesn't bunch up the next ones
        try:
            if control_websockets:
                operator_seen = loop.time()
            elif loop.time() - operator_seen > OPERATOR_LOSS_S:
                for mgr in pairs.values():
                    if mgr.is_mirroring:
                        mgr.stop_teleoperation(fault="Control page closed: mirroring stopped, follower holding")
                if piper_mgr.is_mirroring:
                    piper_mgr.stop_teleop(fault="Control page closed: Piper teleop stopped")
            # Step RL pipeline if active
            if rl_pipe.is_running:
                rl_pipe.step()

            if active_profile == "piper_7dof" and piper_mgr.has_connected_arm():
                await asyncio.to_thread(piper_mgr.step)

            # Each pair has its own serial ports and bus lock, so their bus work runs side by side.
            # A pair with no connected arm does no bus work and reports its cached poses.
            active = [name for name, mgr in pairs.items() if mgr.has_connected_arm]
            stepped = await asyncio.gather(*(asyncio.to_thread(step_pair_bus, pairs[name]) for name in active))
            stepped_at_ns = time.time_ns()
            poses = dict(zip(active, stepped))
            for name, mgr in pairs.items():
                if name not in poses:
                    poses[name] = (dict(mgr.leader.positions), dict(mgr.follower.positions))

            for name, mgr in pairs.items():
                if mgr.is_range_sweeping:
                    leader_pos, follower_pos = poses[name]
                    mgr.update_range_sweep_samples(follower_pos, leader_pos)

            pair_a, pair_b = pairs["A"], pairs["B"]
            a_leader_pos, a_follower_pos = poses["A"]
            b_leader_pos, b_follower_pos = poses["B"]

            # Sync to MuJoCo if not in autonomous training:
            # Direct kinematic forward solver ensures 100% micro-movement mirroring with 0ms lag
            if not rl_pipe.is_running:
                rl_pipe.env.sync_qpos_direct(a_follower_pos)

            mujoco_state = rl_pipe.env.get_state_dict()
            mujoco_state["metrics"] = rl_pipe.metrics
            mujoco_state["history"] = rl_pipe.history[-25:]

            # Pair A's follower is drawn from mujoco.body_transforms. Pair B's arms are drawn only while
            # connected: a disconnected arm's transforms are null so the viewer hides it.
            compute = rl_pipe.env.compute_leader_transforms
            a_leader_transforms = compute(a_leader_pos)
            b_leader_transforms = compute(b_leader_pos) if pair_b.leader.is_connected else None
            b_follower_transforms = compute(b_follower_pos) if pair_b.follower.is_connected else None

            telemetry_a = pair_telemetry(pair_a, a_leader_pos, a_follower_pos, a_leader_transforms)
            telemetry_b = pair_telemetry(pair_b, b_leader_pos, b_follower_pos)
            telemetry_b["leader"]["body_transforms"] = b_leader_transforms
            telemetry_b["follower"]["body_transforms"] = b_follower_transforms

            payload = json.dumps({
                "type": "telemetry",
                "timestamp": round(loop.time(), 3),
                "profile": active_profile,
                **telemetry_a,   # top-level fields stay pair A for clients that predate pair B
                "estopped": any_estopped(),
                "pairs": {"A": telemetry_a, "B": telemetry_b},
                "piper": piper_mgr.telemetry(),
                "mujoco": mujoco_state,
            })

            if connected_websockets:
                coros = [ws.send_str(payload) for ws in connected_websockets]
                await asyncio.gather(*coros, return_exceptions=True)
            if streams:
                record_streams(stepped_at_ns, {"A": telemetry_a, "B": telemetry_b})

        except Exception:
            pass

        await asyncio.sleep(max(0.0, next_tick - loop.time()))


# REST Endpoints. Every arm-specific endpoint takes "pair": "A" | "B" (default "A").
async def api_list_ports(request):
    ports = LeaderFollowerManager.list_available_ports()
    can_ports = await asyncio.to_thread(list_can_ports)   # a USB scan on macOS: keep it off the event loop
    return web.json_response({"success": True, "ports": ports, "can_ports": can_ports})

async def api_connect_arm(request):
    data = await request.json()
    arm_mgr = pair_named(data.get("pair"))
    arm_type = data.get("arm", "follower")
    port = data.get("port", "MOCK")
    baud = int(data.get("baudrate", 1000000))
    mock = bool(data.get("mock", False)) or port == "MOCK"

    target_arm = arm_of(arm_mgr, arm_type)
    holder = None if mock else port_holder(port)
    if holder:
        return web.json_response({"success": False, "message": f"{port} is already open as the {holder}.",
                                  "arm": arm_type, "pair": arm_mgr.pair, "is_mock": target_arm.is_mock})
    if not mock and any(same_device(port, sampled) for sampled in identifying_ports):
        return web.json_response({"success": False, "message": f"Identify is reading {port}; connect when it finishes.",
                                  "arm": arm_type, "pair": arm_mgr.pair, "is_mock": target_arm.is_mock})
    role = arm_assignment.role_of(arm_mgr.pair, target_arm.role)
    refusal = None if mock or data.get("override") else arm_assignment.connect_refusal(arm_assignment.load_assignment(), role, port)
    if refusal:
        return web.json_response({"success": False, "message": refusal, "assignment_conflict": True,
                                  "arm": arm_type, "pair": arm_mgr.pair, "is_mock": target_arm.is_mock})
    success, msg = target_arm.connect(port, baudrate=baud, mock=mock)
    return web.json_response({"success": success, "message": msg, "arm": arm_type, "pair": arm_mgr.pair, "is_mock": target_arm.is_mock})

async def api_get_assignment(request):
    return web.json_response({"success": True, "assignment": arm_assignment.load_assignment()})


async def api_save_assignment(request):
    proposed = (await json_body(request)).get("assignment")
    error = arm_assignment.assignment_error(proposed)
    if error:
        return web.json_response({"success": False, "message": error}, status=400)
    assignment = {role: proposed.get(role) or None for role in arm_assignment.ROLES}
    arm_assignment.save_assignment(assignment)
    log.info("Arm assignment saved: %s", assignment)
    return web.json_response({"success": True, "assignment": assignment})


async def api_identify(request):
    """Which boards move while the operator moves one arm by hand. Reads only; never writes or stiffens a servo."""
    requested_s = float((await json_body(request)).get("seconds", arm_assignment.IDENTIFY_DEFAULT_S))
    if identify_lock.locked():
        return web.json_response({"success": False, "message": "Identify is already running."}, status=409)
    seconds = min(max(requested_s, arm_assignment.IDENTIFY_MIN_S), arm_assignment.IDENTIFY_MAX_S)
    ports = [p["device"] for p in LeaderFollowerManager.list_available_ports()]
    live_readers = {}
    for port in ports:
        held = real_arm_on(port)
        if held:
            live_readers[port] = lambda arm=held[2]: dict(arm.positions)   # the 30 Hz loop keeps these fresh
    async with identify_lock:
        identifying_ports.update(p for p in ports if p not in live_readers)
        try:
            report = await asyncio.to_thread(arm_assignment.identify_boards, ports, live_readers, seconds)
        finally:
            identifying_ports.clear()
    assignment = arm_assignment.load_assignment()
    for entry in report:
        entry["assigned_role"] = arm_assignment.role_holding(assignment, entry["port"])
    return web.json_response({"success": True, "seconds": seconds, "ports": report,
                              "moved_threshold_ticks": arm_assignment.MOVED_THRESHOLD_TICKS})


async def api_disconnect_arm(request):
    data = await request.json()
    arm_mgr = pair_named(data.get("pair"))
    arm_type = data.get("arm", "follower")
    target_arm = arm_of(arm_mgr, arm_type)
    arm_mgr.stop_teleoperation(fault=f"{arm_type} disconnected: mirroring stopped" if arm_mgr.is_mirroring else None)
    success, msg = target_arm.disconnect()
    return web.json_response({"success": success, "message": msg, "arm": arm_type, "pair": arm_mgr.pair})

async def api_teleoperation_toggle(request):
    data = await request.json()
    arm_mgr = pair_named(data.get("pair"))
    enable = bool(data.get("enable", not arm_mgr.is_mirroring))
    ok, message = arm_mgr.start_teleoperation() if enable else (True, arm_mgr.stop_teleoperation() or "Mirroring stopped.")
    return web.json_response({"success": ok, "message": message, "mirroring": arm_mgr.is_mirroring, "pair": arm_mgr.pair})


async def api_estop(request):
    released = emergency_stop_all()
    confirmed = [ok for per_pair in released.values() for ok in per_pair.values()]
    return web.json_response({"success": all(confirmed), "released": released, "estopped": True})


async def api_estop_reset(request):
    for mgr in pairs.values():
        mgr.reset_emergency_stop()
    piper_mgr.reset_emergency_stop()
    return web.json_response({"success": True, "estopped": False})


async def api_profile(request):
    global active_profile
    data = await json_body(request)
    if "profile" not in data:
        return web.json_response({"success": True, "profile": active_profile})
    profile = str(data.get("profile"))
    if profile not in VALID_PROFILES:
        return web.json_response({"success": False, "message": f"Unknown profile {profile!r}."}, status=400)
    if profile != active_profile and piper_mgr.is_mirroring:
        piper_mgr.stop_teleop()
    active_profile = profile
    return web.json_response({"success": True, "profile": active_profile})


async def api_piper_connect(request):
    data = await json_body(request)
    arm_type = data.get("arm", "follower")
    port = data.get("port", "")
    mock = bool(data.get("mock", False)) or port in (SIM_PIPER_PORT, SIM_LEADER_7DOF_PORT, "MOCK")
    if arm_type == "leader":
        if not mock and port:
            held = port_holder(port)
            if held and held != "Piper 7-DOF leader":
                return web.json_response({"success": False, "message": f"{port} is already open as the {held}."})
        ok, msg = await asyncio.to_thread(piper_mgr.leader.connect, port or SIM_LEADER_7DOF_PORT, 1000000, mock)
        return web.json_response({"success": ok, "message": msg, "arm": "leader", "is_mock": piper_mgr.leader.is_mock})
    if arm_type == "follower":
        ok, msg = await asyncio.to_thread(piper_mgr.follower.connect, port or SIM_PIPER_PORT, 1000000, mock)
        return web.json_response({"success": ok, "message": msg, "arm": "follower", "is_mock": piper_mgr.follower.is_mock})
    return web.json_response({"success": False, "message": f"Unknown arm {arm_type!r}."}, status=400)


async def api_piper_disconnect(request):
    data = await json_body(request)
    arm_type = data.get("arm", "follower")
    if piper_mgr.is_mirroring:
        piper_mgr.stop_teleop(fault=f"Piper {arm_type} disconnected: mirroring stopped")
    if arm_type == "leader":
        ok, msg = await asyncio.to_thread(piper_mgr.leader.disconnect)
        return web.json_response({"success": ok, "message": msg, "arm": "leader"})
    if arm_type == "follower":
        ok, msg = await asyncio.to_thread(piper_mgr.follower.disconnect)
        return web.json_response({"success": ok, "message": msg, "arm": "follower"})
    return web.json_response({"success": False, "message": f"Unknown arm {arm_type!r}."}, status=400)


async def api_piper_mode(request):
    data = await json_body(request)
    action = data.get("action", "enable")
    if action == "disable":
        ok, msg = await asyncio.to_thread(piper_mgr.follower.disable_motors)
        return web.json_response({"success": ok, "message": msg, "enabled": piper_mgr.follower.enabled})
    if any_estopped():
        return web.json_response({"success": False, "message": "E-STOP is latched. Reset E-STOP first."}, status=409)
    speed = int(data.get("speed", piper_mgr.follower.speed_pct))
    ok, msg = await asyncio.to_thread(piper_mgr.follower.enable_can_control, speed)
    return web.json_response({"success": ok, "message": msg, "enabled": piper_mgr.follower.enabled})


async def api_piper_joint(request):
    if any_estopped():
        return web.json_response({"success": False, "message": "E-STOP is latched."}, status=409)
    if piper_mgr.is_mirroring:
        return web.json_response({"success": False, "message": "Stop teleoperation before moving individual joints."}, status=409)
    data = await json_body(request)
    joint_id = int(data.get("id", 1))
    value = float(data.get("value", 0.0))
    piper_mgr.follower.set_manual_goal(joint_id, value)
    return web.json_response({"success": True, "id": joint_id, "value": value})


async def api_piper_clear_err(request):
    ok, msg = await asyncio.to_thread(piper_mgr.follower.clear_errors)
    return web.json_response({"success": ok, "message": msg})


async def api_piper_zero(request):
    data = await json_body(request)
    if not data.get("confirm"):
        return web.json_response({"success": False, "message": "Confirmation required to write Piper flash zero."}, status=400)
    if piper_mgr.is_mirroring:
        return web.json_response({"success": False, "message": "Stop teleoperation before zero-calibrating Piper."}, status=409)
    joints = data.get("joints") or [1, 2, 3, 4, 5, 6]
    ok, msg = await asyncio.to_thread(piper_mgr.follower.set_zero, joints)
    return web.json_response({"success": ok, "message": msg})


async def api_piper_leader_calibrate(request):
    data = await json_body(request)
    action = data.get("action")
    if action == "neutral":
        return web.json_response(await asyncio.to_thread(piper_mgr.capture_leader_neutral))
    if action == "sweep_start":
        return web.json_response(await asyncio.to_thread(piper_mgr.start_leader_sweep))
    if action == "sweep_stop":
        return web.json_response(await asyncio.to_thread(piper_mgr.stop_leader_sweep))
    if action == "save":
        return web.json_response(await asyncio.to_thread(piper_mgr.save_leader_calibration))
    return web.json_response({"success": False, "message": f"Unknown calibration action {action!r}."}, status=400)


async def api_piper_teleop(request):
    data = await json_body(request)
    enable = bool(data.get("enable", not piper_mgr.is_mirroring))
    if not enable:
        msg = piper_mgr.stop_teleop()
        return web.json_response({"success": True, "message": msg, "mirroring": False})
    alpha = data.get("alpha")
    speed = data.get("speed")
    ok, msg = await asyncio.to_thread(piper_mgr.start_teleop, alpha, speed)
    return web.json_response({"success": ok, "message": msg, "mirroring": piper_mgr.is_mirroring})

async def api_record_toggle(request):
    data = await request.json()
    arm_mgr = pair_named(data.get("pair"))
    action = data.get("action", "toggle")
    if action == "start":
        arm_mgr.start_recording()
    elif action == "stop":
        arm_mgr.stop_recording()
        # Automatically load recorded trajectory into RL imitation buffer!
        if arm_mgr.recorded_trajectory:
            rl_pipe.load_demonstration(arm_mgr.recorded_trajectory)
    return web.json_response({
        "success": True,
        "pair": arm_mgr.pair,
        "recording": arm_mgr.recording,
        "count": len(arm_mgr.recorded_trajectory),
    })

async def api_get_trajectory(request):
    arm_mgr = pair_named(request.query.get("pair"))
    return web.json_response({
        "success": True,
        "pair": arm_mgr.pair,
        "trajectory": arm_mgr.recorded_trajectory,
    })

async def api_tuning_update(request):
    data = await request.json()
    arm_mgr = pair_named(data.get("pair"))
    servo_id = int(data.get("id", 1))
    p = int(data.get("p", 32))
    i = int(data.get("i", 0))
    d = int(data.get("d", 0))
    overload_limit = int(data.get("overload_limit", 30))
    max_torque = int(data.get("max_torque", 1000))
    offset = int(data.get("offset", 0))

    # Apply to physical Feetech servo
    arm_mgr.follower.apply_tuning(servo_id, p, i, d, max_torque, offset, overload_limit)
    # MuJoCo simulates pair A's follower only
    if arm_mgr is pairs["A"]:
        rl_pipe.env.set_actuator_pid(servo_id, p, d)

    return web.json_response({
        "success": True,
        "pair": arm_mgr.pair,
        "id": servo_id,
        "tuning": arm_mgr.follower.tuning[servo_id],
    })

async def api_rl_task(request):
    data = await request.json()
    task = data.get("task", "trajectory_imitation")
    rl_pipe.set_task(task)
    return web.json_response({"success": True, "task": rl_pipe.env.task_type})

async def api_rl_control(request):
    data = await request.json()
    action = data.get("action", "reset")
    if action == "start":
        rl_pipe.start()
    elif action == "stop":
        rl_pipe.stop()
    elif action == "reset":
        rl_pipe.reset()
    return web.json_response({"success": True, "metrics": rl_pipe.metrics})

async def api_ik_solve(request):
    data = await request.json()
    arm_mgr = pair_named(data.get("pair"))   # IK is pure geometry; the pair is echoed for the caller's follow-up moves
    x = float(data.get("x", 0.0))
    y = float(data.get("y", 0.30))
    z = float(data.get("z", 0.20))
    pitch = float(data.get("pitch", 0.0))
    roll = float(data.get("roll", 0.0))
    angles = solve_analytical_ik(x, y, z, pitch, roll)
    return web.json_response({"success": True, "pair": arm_mgr.pair, "angles": angles})

async def api_auto_identify(request):
    arm_mgr = pair_named((await json_body(request)).get("pair"))
    # The wizard opens the first two USB ports itself, so it must not run while any arm holds a real port.
    busy = [name for name, mgr in pairs.items()
            for arm in (mgr.leader, mgr.follower) if arm.is_connected and not arm.is_mock]
    if busy:
        return web.json_response({"success": False, "message": f"Disconnect the real arms in pair {', '.join(sorted(set(busy)))} first."})
    res = arm_mgr.identify_arms_motion()
    return web.json_response(res)

async def api_calibrate_zero(request):
    arm_mgr = pair_named((await json_body(request)).get("pair"))
    res = arm_mgr.calibrate_zero_pose()
    return web.json_response(res)

async def api_range_sweep(request):
    data = await request.json()
    arm_mgr = pair_named(data.get("pair"))
    action = data.get("action", "start")
    if action == "start":
        res = arm_mgr.start_range_sweep()
    else:
        res = arm_mgr.stop_range_sweep()
    return web.json_response(res)

async def api_calibration_save(request):
    data = await request.json()
    arm_mgr = pair_named(data.get("pair"))
    zero_offsets = data.get("zero_offsets")
    ranges = data.get("ranges")
    res = arm_mgr.save_calibration(zero_offsets=zero_offsets, ranges=ranges)
    return web.json_response(res)

def connect_assigned_arms():
    """Reconnects the saved assignment after a restart; boards that are unplugged or held elsewhere are skipped."""
    for role, port in arm_assignment.load_assignment().items():
        if not port or not os.path.exists(port) or port_holder(port) or port_holders(port):   # Studio or another program (the recorder) has it
            continue
        pair, kind = arm_assignment.ROLE_ARMS[role]
        ok, msg = arm_of(pairs[pair], kind).connect(port)
        log.info("Autoconnect %s on %s: %s", role, port, msg if ok else f"failed: {msg}")


async def start_background_tasks(app):
    global streams
    if BREWRIC_URL:
        streams = StudioStreams(BREWRIC_URL)
    if AUTOCONNECT:
        await asyncio.to_thread(connect_assigned_arms)
    app["broadcast_task"] = asyncio.create_task(broadcast_loop())

async def stop_background_tasks(app):
    """First on shutdown: aiohttp then waits up to shutdown_timeout (60 s) for open handlers, and meanwhile the
    loop would keep polling the boards. Stop the loop and close the browsers' sockets so the process exits now."""
    app["broadcast_task"].cancel()
    with contextlib.suppress(asyncio.CancelledError):
        await app["broadcast_task"]
    await asyncio.gather(*(ws.close(code=WSCloseCode.GOING_AWAY, message=b"Studio is shutting down")
                           for ws in list(connected_websockets)), return_exceptions=True)

async def cleanup_background_tasks(app):
    global streams
    if streams:
        closing, streams = streams, None
        await asyncio.to_thread(closing.close)

async def index_handler(request):
    return web.FileResponse(os.path.join(static_dir, "index.html"))

async def api_session(request):
    return web.json_response({"control": may_control(request)})

@web.middleware
async def local_origin_only(request, handler):
    """LAN peers may only read. Locally, any website open in the same browser could otherwise POST arm commands."""
    if request.method == "GET":
        return await handler(request)
    if not is_loopback_peer(request):
        return web.json_response({"success": False, "message": VIEW_ONLY_MESSAGE}, status=403)
    if not is_local_origin(request):
        raise web.HTTPForbidden(text="Arm commands are accepted only from this computer's pages.")
    return await handler(request)


def init_app(mount=None):
    """mount(app), if given, adds routes ahead of the static catch-all (the desktop app's /api/desktop/*)."""
    app = web.Application(middlewares=[local_origin_only])
    app.router.add_get("/", index_handler)
    app.router.add_get("/ws/telemetry", websocket_handler)
    app.router.add_get("/api/session", api_session)
    app.router.add_get("/api/ports", api_list_ports)
    app.router.add_post("/api/connect", api_connect_arm)
    app.router.add_get("/api/assignment", api_get_assignment)
    app.router.add_post("/api/assignment", api_save_assignment)
    app.router.add_post("/api/identify", api_identify)
    app.router.add_post("/api/disconnect", api_disconnect_arm)
    app.router.add_post("/api/teleoperation/toggle", api_teleoperation_toggle)
    app.router.add_post("/api/estop", api_estop)
    app.router.add_post("/api/estop/reset", api_estop_reset)
    app.router.add_post("/api/trajectory/record", api_record_toggle)
    app.router.add_get("/api/trajectory/data", api_get_trajectory)
    app.router.add_post("/api/tuning/update", api_tuning_update)
    app.router.add_post("/api/rl/task", api_rl_task)
    app.router.add_post("/api/rl/control", api_rl_control)
    app.router.add_post("/api/ik/solve", api_ik_solve)
    app.router.add_post("/api/hardware/auto_identify", api_auto_identify)
    app.router.add_post("/api/hardware/calibrate_zero", api_calibrate_zero)
    app.router.add_post("/api/calibration/zero", api_calibrate_zero)
    app.router.add_post("/api/calibration/range_sweep", api_range_sweep)
    app.router.add_post("/api/calibration/save", api_calibration_save)
    app.router.add_post("/api/profile", api_profile)
    app.router.add_get("/api/profile", api_profile)
    app.router.add_post("/api/piper/connect", api_piper_connect)
    app.router.add_post("/api/piper/disconnect", api_piper_disconnect)
    app.router.add_post("/api/piper/mode", api_piper_mode)
    app.router.add_post("/api/piper/joint", api_piper_joint)
    app.router.add_post("/api/piper/clear_err", api_piper_clear_err)
    app.router.add_post("/api/piper/zero", api_piper_zero)
    app.router.add_post("/api/piper/leader/calibrate", api_piper_leader_calibrate)
    app.router.add_post("/api/piper/teleop", api_piper_teleop)
    if BREWRIC_URL:
        Blocks(lambda: streams, may_control).mount(app)   # before the static catch-all
    if mount is not None:
        mount(app)
    else:   # plain Studio: static/js/desktop.js asks, and gets a quiet "no" instead of a 404 in the console
        app.router.add_get("/api/desktop/info", lambda request: web.json_response({"desktop": False}))

    app.router.add_static("/", path=static_dir, show_index=True)
    app.on_startup.append(start_background_tasks)
    app.on_shutdown.append(stop_background_tasks)
    app.on_cleanup.append(cleanup_background_tasks)
    return app

if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
    logging.getLogger("aiohttp.access").setLevel(logging.WARNING)
    app = init_app()
    # Unauthenticated arm control: listen on this machine only unless SO101_HOST says otherwise.
    web.run_app(app, host=os.environ.get("SO101_HOST", "127.0.0.1"), port=int(os.environ.get("SO101_PORT", "8080")))
