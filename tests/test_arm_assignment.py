"""
Risk pinned: the left and right boards get mixed up. A port saved as one role must not be opened as another
unless the operator confirms (override); LAN viewers can't change the assignment; identify names the board
that moved. No real serial port is opened: the boards here are fake paths and identify reads fake readers.
"""

import itertools
import json

import pytest

import arm_assignment
import server
from test_lan_view_only import LAN_PEER, LOCAL_PAGE, run_client

LEFT_LEADER_BOARD = "/dev/cu.usbmodemTEST0227351"
RIGHT_LEADER_BOARD = "/dev/cu.usbmodemTEST0164741"
HAND_MOVE_TICKS = 300
JITTER_TICKS = 6


@pytest.fixture(autouse=True)
def saved_assignment(tmp_path, monkeypatch):
    path = tmp_path / "arm_assignment.json"
    monkeypatch.setattr(arm_assignment, "ASSIGNMENT_PATH", str(path))
    assignment = dict.fromkeys(arm_assignment.ROLES)
    assignment.update(left_leader=LEFT_LEADER_BOARD, right_leader=RIGHT_LEADER_BOARD)
    path.write_text(json.dumps(assignment))
    return path


def connect(body):
    async def scenario(client):
        res = await client.post("/api/connect", json=body, headers=LOCAL_PAGE)
        return await res.json()
    return run_client("127.0.0.1", scenario)


def test_connect_refuses_a_board_saved_as_another_role():
    body = connect({"pair": "A", "arm": "leader", "port": LEFT_LEADER_BOARD})
    assert body["success"] is False and body["assignment_conflict"] is True
    assert body["message"] == "…227351 is the Left leader; pick the Right leader board or change the assignment in Settings."
    assert not server.pairs["A"].leader.is_connected


def test_override_skips_the_assignment_check():
    body = connect({"pair": "A", "arm": "leader", "port": LEFT_LEADER_BOARD, "override": True})
    # The fake path then fails to open: the refusal was skipped and the real open was attempted.
    assert "assignment_conflict" not in body
    assert body["message"].startswith(f"Failed to open physical port {LEFT_LEADER_BOARD}")


def test_lan_viewer_cannot_change_the_assignment(saved_assignment):
    before = saved_assignment.read_text()

    async def scenario(client):
        res = await client.post("/api/assignment", json={"assignment": {"right_leader": LEFT_LEADER_BOARD}}, headers=LOCAL_PAGE)
        return res.status

    assert run_client(LAN_PEER, scenario) == 403
    assert saved_assignment.read_text() == before


def test_one_board_cannot_hold_two_roles(saved_assignment):
    before = saved_assignment.read_text()

    async def scenario(client):
        res = await client.post("/api/assignment", headers=LOCAL_PAGE, json={"assignment": {
            "left_leader": LEFT_LEADER_BOARD, "left_follower": LEFT_LEADER_BOARD.replace("cu.", "tty.")}})
        return res.status, await res.json()

    status, body = run_client("127.0.0.1", scenario)
    assert status == 400 and "both the Left leader and the Left follower" in body["message"]
    assert saved_assignment.read_text() == before


def test_identify_names_the_board_moved_by_hand():
    still = itertools.cycle([{1: 2048, 2: 1000}, {1: 2048 + JITTER_TICKS, 2: 1000}])
    moved = itertools.cycle([{1: 2048, 2: 1000}, {1: 2048, 2: 1000 + HAND_MOVE_TICKS}])
    clock = itertools.count()   # one fake second per sample round
    report = arm_assignment.detect_motion(
        {RIGHT_LEADER_BOARD: lambda: next(still), LEFT_LEADER_BOARD: lambda: next(moved)},
        seconds=4, clock=lambda: next(clock), sleep=lambda _s: None)
    assert report == [
        {"port": LEFT_LEADER_BOARD, "moved_joints": [2], "max_delta_ticks": HAND_MOVE_TICKS},
        {"port": RIGHT_LEADER_BOARD, "moved_joints": [], "max_delta_ticks": JITTER_TICKS},
    ]
