"""
Which physical board (USB serial port) plays which arm role, saved in config/arm_assignment.json, and the
read-only motion check that tells the operator which board they are moving by hand.
Roles map onto pairs as the console shows them: pair A is the right pair, pair B the left one.
"""

import json
import logging
import os
import time

import serial

from hardware.arm_controller import CONFIG_DIR, SO100ArmDevice

log = logging.getLogger("so101.assignment")

ROLE_ARMS = {   # role -> (pair, arm)
    "right_leader": ("A", "leader"),
    "right_follower": ("A", "follower"),
    "left_leader": ("B", "leader"),
    "left_follower": ("B", "follower"),
}
ROLES = tuple(ROLE_ARMS)
# The four boards on the bench when assignment was added (2026-12-07); written only when no file exists yet.
SEED_ASSIGNMENT = {
    "right_leader": "/dev/cu.usbmodem5CE51164741",
    "right_follower": "/dev/cu.usbmodem5CE51221671",
    "left_leader": "/dev/cu.usbmodem5CE51227351",
    "left_follower": "/dev/cu.usbmodem5CE51134971",
}
ASSIGNMENT_PATH = os.path.join(CONFIG_DIR, "arm_assignment.json")

SHORT_SERIAL_CHARS = 6
IDENTIFY_DEFAULT_S = 8
IDENTIFY_MIN_S = 2
IDENTIFY_MAX_S = 20
IDENTIFY_SAMPLE_PERIOD_S = 0.05
MOVED_THRESHOLD_TICKS = 40      # ~3.5 degrees: more than servo jitter, less than any deliberate nudge by hand
IDENTIFY_BAUD = 1000000
IDENTIFY_SERIAL_TIMEOUT_S = 0.015


def same_device(a, b):
    """macOS exposes each USB serial adapter twice, as /dev/cu.X and /dev/tty.X."""
    norm = lambda p: os.path.basename(p).replace("tty.", "cu.", 1)
    return norm(a) == norm(b)


def role_label(role):
    return role.replace("_", " ").capitalize()   # "right_leader" -> "Right leader"


def short_board(port):
    return "…" + os.path.basename(port)[-SHORT_SERIAL_CHARS:]


def role_of(pair, arm):
    return next(role for role, pair_arm in ROLE_ARMS.items() if pair_arm == (pair, arm))


def role_holding(assignment, port):
    return next((role for role, board in assignment.items() if board and same_device(board, port)), None)


def save_assignment(assignment):
    os.makedirs(os.path.dirname(ASSIGNMENT_PATH), exist_ok=True)
    tmp_path = ASSIGNMENT_PATH + ".tmp"
    with open(tmp_path, "w") as f:
        json.dump(assignment, f, indent=2)
    os.replace(tmp_path, ASSIGNMENT_PATH)


def load_assignment():
    """{role: port or None} for every role; seeds the file with the bench's four boards the first time."""
    if not os.path.exists(ASSIGNMENT_PATH):
        save_assignment(SEED_ASSIGNMENT)
        log.info("Seeded %s with the four known boards", ASSIGNMENT_PATH)
    with open(ASSIGNMENT_PATH) as f:
        stored = json.load(f)
    return {role: stored.get(role) or None for role in ROLES}


def assignment_error(assignment):
    """Why a proposed {role: port or None} can't be saved, or None. A board may hold at most one role."""
    if not isinstance(assignment, dict):
        return "Send {\"assignment\": {role: port}}."
    unknown = sorted(set(assignment) - set(ROLES))
    if unknown:
        return f"Unknown roles {unknown}: use {list(ROLES)}."
    boards = [(role, board) for role, board in assignment.items() if board]
    if any(not isinstance(board, str) for _, board in boards):
        return "Each board must be a serial port path or null."
    for i, (role, board) in enumerate(boards):
        clash = next((other for other, other_board in boards[i + 1:] if same_device(board, other_board)), None)
        if clash:
            return f"{short_board(board)} can't be both the {role_label(role)} and the {role_label(clash)}."
    return None


def connect_refusal(assignment, role, port):
    """Why `port` mustn't be opened as `role`, or None: it is refused only when another role owns the board."""
    owner = role_holding(assignment, port)
    if owner is None or owner == role:
        return None
    return (f"{short_board(port)} is the {role_label(owner)}; pick the {role_label(role)} board "
            f"or change the assignment in Settings.")


def answered_positions(arm):
    """Only the joints that answered this read, so a servo that stays silent never looks like it moved."""
    answered_before = dict(arm.read_ok_at)
    positions = arm.read_positions()
    return {sid: ticks for sid, ticks in positions.items() if arm.read_ok_at[sid] != answered_before[sid]}


def open_read_only(port):
    """An arm on `port` that only sends READ packets. It skips connect() (a leader's connect writes torque off);
    close it with arm.serial.close(), never disconnect(), which writes torque off too."""
    arm = SO100ArmDevice(f"identify {short_board(port)}")
    arm.serial = serial.Serial(port, baudrate=IDENTIFY_BAUD, timeout=IDENTIFY_SERIAL_TIMEOUT_S, exclusive=True)
    arm.port_name, arm.is_connected, arm.is_mock = port, True, False
    return arm


def detect_motion(readers, seconds, clock=time.monotonic, sleep=time.sleep):
    """Samples every reader (port -> callable returning {joint: ticks}) for `seconds`; returns per port the
    joints that travelled more than MOVED_THRESHOLD_TICKS and the largest travel, largest first."""
    ranges = {port: {} for port in readers}   # port -> {joint: [min, max]}
    deadline = clock() + seconds
    while clock() < deadline:
        for port, read in readers.items():
            for joint, ticks in read().items():
                low_high = ranges[port].setdefault(joint, [ticks, ticks])
                low_high[0], low_high[1] = min(low_high[0], ticks), max(low_high[1], ticks)
        sleep(IDENTIFY_SAMPLE_PERIOD_S)
    report = []
    for port, joints in ranges.items():
        travel = {joint: high - low for joint, (low, high) in joints.items()}
        report.append({
            "port": port,
            "moved_joints": sorted(joint for joint, ticks in travel.items() if ticks > MOVED_THRESHOLD_TICKS),
            "max_delta_ticks": max(travel.values(), default=0),
        })
    return sorted(report, key=lambda entry: entry["max_delta_ticks"], reverse=True)


def identify_boards(ports, live_readers, seconds):
    """Motion report for every port. Ports Studio already holds are read through `live_readers` (port -> callable);
    the rest are opened read-only for the window and closed after. Blocking: run it in a worker thread."""
    readers, opened, failed = dict(live_readers), [], []
    for port in ports:
        if port in readers:
            continue
        try:
            arm = open_read_only(port)
        except (serial.SerialException, OSError) as e:
            log.warning("Identify could not open %s: %s", port, e)
            failed.append({"port": port, "moved_joints": [], "max_delta_ticks": 0, "error": str(e)})
            continue
        opened.append(arm)
        readers[port] = lambda arm=arm: answered_positions(arm)
    try:
        return detect_motion(readers, seconds) + failed
    finally:
        for arm in opened:
            arm.serial.close()
