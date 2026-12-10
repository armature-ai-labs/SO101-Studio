"""
The four SO-101 arms on the bench: which board each is, its LeRobot id, and where LeRobot keeps its calibration file.
Boards come from Studio's config/arm_assignment.json (arm_assignment.py); the ids are the ones the lab recorder uses.
"""

import os
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

import arm_assignment
from lerobot.robots.so_follower import SOFollower
from lerobot.teleoperators.so_leader import SOLeader
from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, ROBOTS, TELEOPERATORS

LEROBOT_IDS = {
    "right_follower": "arm-so101-02",
    "right_leader": "arm-so101-02-leader",
    "left_follower": "arm-so101-01",
    "left_leader": "arm-so101-01-leader",
}
# Picker order: as seen from the operator's seat, left pair first.
ROLE_ORDER = ("left_follower", "left_leader", "right_follower", "right_leader")


@dataclass(frozen=True)
class Arm:
    role: str           # arm_assignment role, e.g. "right_follower"
    label: str          # "Right follower"
    kind: str           # "follower" (LeRobot robot so101_follower) or "leader" (teleoperator so101_leader)
    pair: str           # Studio pair: "A" right, "B" left
    port: str | None    # /dev/cu.usbmodem…, None when no board is assigned
    board: str          # short board name for display, e.g. "…221671"
    lerobot_id: str
    calibration_dir: str

    @property
    def calibration_path(self):
        return Path(self.calibration_dir) / f"{self.lerobot_id}.json"

    def to_json(self):
        path = self.calibration_path
        modified = datetime.fromtimestamp(path.stat().st_mtime).isoformat(timespec="seconds") if path.is_file() else None
        return {**asdict(self), "calibration_path": str(path), "calibration_modified": modified}


def calibration_dir(kind, root):
    """LeRobot's own layout: <root>/robots/so_follower or <root>/teleoperators/so_leader."""
    if kind == "follower":
        return Path(root) / ROBOTS / SOFollower.name
    return Path(root) / TELEOPERATORS / SOLeader.name


def load_arms(calibration_root=None):
    """{role: Arm}. calibration_root defaults to LeRobot's HF_LEROBOT_CALIBRATION (~/.cache/huggingface/lerobot/calibration)."""
    root = calibration_root or HF_LEROBOT_CALIBRATION
    boards = arm_assignment.load_assignment()
    arms = {}
    for role in ROLE_ORDER:
        pair, kind = arm_assignment.ROLE_ARMS[role]
        port = boards.get(role)
        arms[role] = Arm(
            role=role,
            label=arm_assignment.role_label(role),
            kind=kind,
            pair=pair,
            port=port,
            board=arm_assignment.short_board(port) if port else "no board assigned",
            lerobot_id=LEROBOT_IDS[role],
            calibration_dir=os.fspath(calibration_dir(kind, root)),
        )
    return arms
