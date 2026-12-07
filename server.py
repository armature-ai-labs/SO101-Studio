"""
NexARM / SO-ARM101 Studio Web Server & MuJoCo Teleoperation Engine.
Combines ThinkRobotics SO-ARM101 hardware control (Feetech STS3215),
leader-follower teleoperation, analytical IK, and multi-task MuJoCo RL training.
"""

import os
import json
import asyncio
from aiohttp import web, WSMsgType

from hardware.arm_controller import LeaderFollowerManager, solve_analytical_ik, forward_kinematics
from mujoco_env.rl_pipeline import RLPipeline
from mujoco_env.so100_env import deg_to_ticks, ticks_to_deg, JOINT_CONFIGS

app_dir = os.path.dirname(os.path.abspath(__file__))
static_dir = os.path.join(app_dir, "static")

arm_mgr = LeaderFollowerManager()
rl_pipe = RLPipeline()

connected_websockets = set()

# Arms start disconnected; user connects via UI 'Connect' button or 'Auto-Detect' wizard
print("[*] SO-ARM101 Studio Initialized. Waiting for user hardware connection...")

async def websocket_handler(request):
    ws = web.WebSocketResponse()
    await ws.prepare(request)
    connected_websockets.add(ws)

    try:
        async for msg in ws:
            if msg.type == WSMsgType.TEXT:
                data = json.loads(msg.data)
                cmd = data.get("action")
                if cmd == "set_joint":
                    target = data.get("target", "follower")
                    joint_id = int(data.get("id", 1))
                    ticks = int(data.get("ticks", 2048))
                    if target in ("follower", "both"):
                        arm_mgr.follower.write_position(joint_id, ticks)
                    if target in ("leader", "both"):
                        arm_mgr.leader.write_position(joint_id, ticks)
                elif cmd == "sync_joints":
                    target = data.get("target", "follower")
                    ticks_dict = {int(k): int(v) for k, v in data.get("positions", {}).items()}
                    if target in ("follower", "both"):
                        arm_mgr.follower.write_all_positions(ticks_dict)
                    if target in ("leader", "both"):
                        arm_mgr.leader.write_all_positions(ticks_dict)
                elif cmd == "set_torque":
                    arm = arm_mgr.leader if data.get("arm") == "leader" else arm_mgr.follower
                    servo_id = data.get("id")
                    enable = bool(data.get("enable", True))
                    if servo_id == "all":
                        arm.set_all_torque(enable)
                    else:
                        arm.set_torque(int(servo_id), enable)
            elif msg.type == WSMsgType.ERROR:
                pass
    finally:
        connected_websockets.remove(ws)
    return ws


async def broadcast_loop():
    """Streams telemetry at 30 Hz to all connected clients with synchronized serial bus handling."""
    while True:
        try:
            # Step RL pipeline if active
            if rl_pipe.is_running:
                rl_pipe.step()

            # Atomic sequential teleoperation or independent read
            if arm_mgr.is_mirroring:
                leader_pos, follower_pos = arm_mgr.teleop_step()
            else:
                leader_pos = arm_mgr.leader.read_positions()
                follower_pos = arm_mgr.follower.read_positions()

            # Live range of motion sweeping (records min/max on whichever arm operator sweeps)
            if arm_mgr.is_range_sweeping:
                arm_mgr.update_range_sweep_samples(follower_pos, leader_pos)
            
            # Sync to MuJoCo if not in autonomous training:
            # Direct kinematic forward solver ensures 100% micro-movement mirroring with 0ms lag
            if not rl_pipe.is_running:
                rl_pipe.env.sync_qpos_direct(follower_pos)

            mujoco_state = rl_pipe.env.get_state_dict()
            mujoco_state["metrics"] = rl_pipe.metrics
            mujoco_state["history"] = rl_pipe.history[-25:]

            leader_transforms = rl_pipe.env.compute_leader_transforms(leader_pos)

            payload = json.dumps({
                "type": "telemetry",
                "timestamp": round(asyncio.get_event_loop().time(), 3),
                "leader": {
                    "connected": arm_mgr.leader.is_connected,
                    "is_mock": arm_mgr.leader.is_mock,
                    "port": arm_mgr.leader.port_name,
                    "positions": leader_pos,
                    "torques": arm_mgr.leader.torques,
                    "body_transforms": leader_transforms,
                },
                "follower": {
                    "connected": arm_mgr.follower.is_connected,
                    "is_mock": arm_mgr.follower.is_mock,
                    "port": arm_mgr.follower.port_name,
                    "positions": follower_pos,
                    "torques": arm_mgr.follower.torques,
                },
                "calibration": {
                    "is_sweeping": arm_mgr.is_range_sweeping,
                    "sweep_data": arm_mgr.range_sweep_data,
                    "zero_offsets": arm_mgr.calibrated_zero_offsets,
                    "ranges": arm_mgr.calibrated_ranges,
                },
                "tuning": arm_mgr.follower.tuning,
                "mirroring": arm_mgr.is_mirroring,
                "latency_ms": arm_mgr.latency_ms,
                "recording": arm_mgr.recording,
                "recorded_count": len(arm_mgr.recorded_trajectory),
                "mujoco": mujoco_state,
            })

            if connected_websockets:
                coros = [ws.send_str(payload) for ws in connected_websockets]
                await asyncio.gather(*coros, return_exceptions=True)

        except Exception:
            pass

        await asyncio.sleep(0.033)


# REST Endpoints
async def api_list_ports(request):
    ports = arm_mgr.list_available_ports()
    return web.json_response({"success": True, "ports": ports})

async def api_connect_arm(request):
    data = await request.json()
    arm_type = data.get("arm", "follower")
    port = data.get("port", "MOCK")
    baud = int(data.get("baudrate", 1000000))
    mock = bool(data.get("mock", False)) or port == "MOCK"

    target_arm = arm_mgr.leader if arm_type == "leader" else arm_mgr.follower
    success, msg = target_arm.connect(port, baudrate=baud, mock=mock)
    return web.json_response({"success": success, "message": msg, "arm": arm_type, "is_mock": target_arm.is_mock})

async def api_disconnect_arm(request):
    data = await request.json()
    arm_type = data.get("arm", "follower")
    target_arm = arm_mgr.leader if arm_type == "leader" else arm_mgr.follower
    success, msg = target_arm.disconnect()
    return web.json_response({"success": success, "message": msg, "arm": arm_type})

async def api_teleoperation_toggle(request):
    data = await request.json()
    enable = bool(data.get("enable", not arm_mgr.is_mirroring))
    if enable:
        arm_mgr.start_teleoperation()
    else:
        arm_mgr.stop_teleoperation()
    return web.json_response({"success": True, "mirroring": arm_mgr.is_mirroring})

async def api_record_toggle(request):
    data = await request.json()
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
        "recording": arm_mgr.recording,
        "count": len(arm_mgr.recorded_trajectory),
    })

async def api_get_trajectory(request):
    return web.json_response({
        "success": True,
        "trajectory": arm_mgr.recorded_trajectory,
    })

async def api_tuning_update(request):
    data = await request.json()
    servo_id = int(data.get("id", 1))
    p = int(data.get("p", 32))
    i = int(data.get("i", 0))
    d = int(data.get("d", 0))
    overload_limit = int(data.get("overload_limit", 30))
    max_torque = int(data.get("max_torque", 1000))
    offset = int(data.get("offset", 0))

    # Apply to physical Feetech servo
    arm_mgr.follower.apply_tuning(servo_id, p, i, d, max_torque, offset, overload_limit)
    # Sync with MuJoCo actuator gains
    rl_pipe.env.set_actuator_pid(servo_id, p, d)

    return web.json_response({
        "success": True,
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
    x = float(data.get("x", 0.0))
    y = float(data.get("y", 0.30))
    z = float(data.get("z", 0.20))
    pitch = float(data.get("pitch", 0.0))
    roll = float(data.get("roll", 0.0))
    angles = solve_analytical_ik(x, y, z, pitch, roll)
    return web.json_response({"success": True, "angles": angles})

async def api_auto_identify(request):
    res = arm_mgr.identify_arms_motion()
    return web.json_response(res)

async def api_calibrate_zero(request):
    res = arm_mgr.calibrate_zero_pose()
    return web.json_response(res)

async def api_range_sweep(request):
    data = await request.json()
    action = data.get("action", "start")
    if action == "start":
        res = arm_mgr.start_range_sweep()
    else:
        res = arm_mgr.stop_range_sweep()
    return web.json_response(res)

async def api_calibration_save(request):
    data = await request.json()
    zero_offsets = data.get("zero_offsets")
    ranges = data.get("ranges")
    res = arm_mgr.save_calibration(zero_offsets=zero_offsets, ranges=ranges)
    return web.json_response(res)

async def start_background_tasks(app):
    app["broadcast_task"] = asyncio.create_task(broadcast_loop())

async def cleanup_background_tasks(app):
    try:
        app["broadcast_task"].cancel()
        await app["broadcast_task"]
    except asyncio.CancelledError:
        pass

async def index_handler(request):
    return web.FileResponse(os.path.join(static_dir, "index.html"))

def init_app():
    app = web.Application()
    app.router.add_get("/", index_handler)
    app.router.add_get("/ws/telemetry", websocket_handler)
    app.router.add_get("/api/ports", api_list_ports)
    app.router.add_post("/api/connect", api_connect_arm)
    app.router.add_post("/api/disconnect", api_disconnect_arm)
    app.router.add_post("/api/teleoperation/toggle", api_teleoperation_toggle)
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
    
    app.router.add_static("/", path=static_dir, show_index=True)
    app.on_startup.append(start_background_tasks)
    app.on_cleanup.append(cleanup_background_tasks)
    return app

if __name__ == "__main__":
    app = init_app()
    web.run_app(app, host="0.0.0.0", port=8080)
