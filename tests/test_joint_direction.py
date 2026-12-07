"""
Risk pinned: the 3D view mirrors a real joint. Turning a real SO-101's shoulder pan to the arm's own right once drew
the twin turning left (raising J1's ticks turns the real arm clockwise seen from above). The hover and Align arrows in
static/js/joints.js must turn the way the FK does.
Run: .venv/bin/python -m pytest tests/test_joint_direction.py
"""

import os
import re
import sys

import numpy as np

STUDIO_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, STUDIO_DIR)

from mujoco_env.so100_env import SO100MujocoEnv  # noqa: E402 - needs the Studio root on sys.path

CENTRE_TICKS = 2048
PAN_STEP_TICKS = 200
TIP_BODY = "gripper"


def tip_xz(env, pan_ticks):
    """The gripper's position seen from above, in the 3D view's frame (three.js: +y is up)."""
    pos = env.compute_leader_transforms({1: pan_ticks})[TIP_BODY]["pos"]
    return np.array([pos[0], pos[2]])


def test_raising_pan_ticks_turns_the_arm_clockwise_seen_from_above():
    env = SO100MujocoEnv()
    before = tip_xz(env, CENTRE_TICKS)
    after = tip_xz(env, CENTRE_TICKS + PAN_STEP_TICKS)
    # Turn about +y (up) from `before` to `after`; looking down from +y onto the (x, z) plane, negative is clockwise.
    turn_about_up = before[1] * after[0] - before[0] * after[1]
    assert turn_about_up < 0


def test_hint_arrow_axes_follow_the_joint_direction_table():
    from mujoco_env.so100_env import JOINT_DIRECTION

    env = SO100MujocoEnv()
    joints_js = open(os.path.join(STUDIO_DIR, "static", "js", "joints.js")).read()
    js_axes = {int(jid): [float(v) for v in axis.split(",")]
               for jid, axis in re.findall(r"\{ id: (\d+),.*?axis: \[([^\]]*)\]", joints_js, re.S)}
    for joint_id, direction in JOINT_DIRECTION.items():
        mjcf_axis = env.model.jnt_axis[env.joint_ids[joint_id - 1]]
        assert js_axes[joint_id] == (direction * mjcf_axis).tolist(), f"J{joint_id}"
