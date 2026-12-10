"""
Risk pinned: a joint slider dragged end to end (or an IK jump) sent the follower straight to a far
goal at full servo speed. Manual goals must reach the arm at most MAX_STEP_TICKS per loop cycle,
and an E-stop must drop any goal still in flight. Run: .venv/bin/python -m pytest tests/test_manual_moves.py
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from hardware.arm_controller import MAX_STEP_TICKS, LeaderFollowerManager

FAR_GOAL_TICKS = 3500
CYCLES_TO_SETTLE = 60


def connected_pair():
    mgr = LeaderFollowerManager()
    mgr.leader.connect("MOCK", mock=True)
    mgr.follower.connect("MOCK", mock=True)
    return mgr


def test_far_manual_goal_is_walked_at_capped_speed():
    follower = connected_pair().follower
    start = follower.read_positions()[1]
    follower.set_manual_goal(1, FAR_GOAL_TICKS)

    trace = [start]
    for _ in range(CYCLES_TO_SETTLE):
        follower.step_manual_goals()
        trace.append(follower.read_positions()[1])

    assert max(abs(b - a) for a, b in zip(trace, trace[1:])) <= MAX_STEP_TICKS
    assert trace[-1] == FAR_GOAL_TICKS
    assert follower.manual_goals == {}


def test_estop_drops_goals_in_flight():
    mgr = connected_pair()
    mgr.follower.set_manual_goal(2, FAR_GOAL_TICKS)
    mgr.follower.step_manual_goals()
    mgr.emergency_stop()
    mgr.reset_emergency_stop()

    held = mgr.follower.read_positions()[2]
    for _ in range(CYCLES_TO_SETTLE):
        mgr.follower.step_manual_goals()

    assert mgr.follower.read_positions()[2] == held


def test_loaded_joint_goal_keeps_walking_past_one_step():
    """Risk pinned: a soft follower holding the arm's weight barely moves; if each step restarts from the
    measured pose the goal never gets more than one step ahead and the joint stalls (seen on the real elbow)."""
    follower = connected_pair().follower
    start = follower.read_positions()[3]
    follower.set_manual_goal(3, start - 1000)
    original_write = follower.write_all_positions
    follower.write_all_positions = lambda goals, **kw: follower.target_positions.update(goals)   # the joint doesn't move
    for _ in range(5):
        follower.step_manual_goals()
    follower.write_all_positions = original_write
    assert follower.target_positions[3] == start - 5 * MAX_STEP_TICKS


def test_streamed_goals_keep_walking_while_the_joint_lags():
    """Risk pinned: replay sends a goal every cycle; restarting each one from the measured pose made the goal
    flip between the target and the lagging joint (jitter on the real shoulder and elbow)."""
    follower = connected_pair().follower
    start = follower.read_positions()[2]
    original_write = follower.write_all_positions
    follower.write_all_positions = lambda goals, **kw: follower.target_positions.update(goals)   # the joint doesn't move
    for cycle in range(1, 6):
        follower.set_manual_goal(2, start - cycle * MAX_STEP_TICKS)   # each new goal is reached by this cycle's step
        follower.step_manual_goals()
    follower.write_all_positions = original_write
    assert follower.target_positions[2] == start - 5 * MAX_STEP_TICKS
