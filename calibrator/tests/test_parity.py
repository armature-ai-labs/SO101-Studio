"""
Risk pinned: the web wizard must leave the servos and the calibration file exactly as `lerobot-calibrate` does.
Each case runs LeRobot's own calibrate() (its input() and Enter check answered by the script) and the wizard's
CalibrationSession against identical pretend arms, then compares every byte written to the servos, the final
register files, and the JSON file.

    cd SO101-Studio && ~/Personal/brewric-research/lab/lerobot-venv/bin/python -m unittest calibrator.tests.test_parity -v
"""

import asyncio
import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

from lerobot.motors import motors_bus

from calibrator.arms import Arm, calibration_dir
from calibrator.fake_bus import FakeServoArm, ScriptedMotion, install, seed_servos
from calibrator.session import CalibrationSession, make_device
from calibrator.studio_link import FakeStudioLink

READS_PER_SEGMENT = 5
SWEEP_POLL_S = 0.01
CALIBRATION_FIELDS = {"id", "drive_mode", "homing_offset", "range_min", "range_max"}
MOTORS = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"}
PREVIOUS_FILE = {m: {"id": i, "drive_mode": 0, "homing_offset": 0, "range_min": 1000, "range_max": 3000}
                 for i, m in enumerate(sorted(MOTORS), start=1)}


def pretend_arm():
    seeds = seed_servos()
    return FakeServoArm(seeds, ScriptedMotion(seeds, approach=0, segment=READS_PER_SEGMENT, per_read=True))


def bench_arm(kind, root):
    lerobot_id = "parity-follower" if kind == "follower" else "parity-leader"
    return Arm(role=f"right_{kind}", label=f"Right {kind}", kind=kind, pair="A", port="/dev/cu.fake-parity",
               board="fake", lerobot_id=lerobot_id, calibration_dir=str(calibration_dir(kind, root)))


def seed_previous_file(arm):
    arm.calibration_path.parent.mkdir(parents=True, exist_ok=True)
    arm.calibration_path.write_text(json.dumps(PREVIOUS_FILE, indent=4))


class OneArmRig:
    def __init__(self, servo_arm):
        self.servo_arm, self.studio = servo_arm, FakeStudioLink()

    def holders(self, arm):
        return []

    def attach(self, device):
        install(device.bus, self.servo_arm)


class NoKinematics:
    async def transforms(self, ticks):
        return None


def run_terminal(arm, servo_arm, interrupt_ranges=False):
    """scripts/lerobot_calibrate.py: connect(calibrate=False); try: calibrate() finally: disconnect()."""
    device = make_device(arm, Path(arm.calibration_dir).parent.parent)
    install(device.bus, servo_arm)

    def enter_pressed():
        if interrupt_ranges and servo_arm.sweep_done:
            raise KeyboardInterrupt
        return servo_arm.sweep_done

    with (patch("builtins.input", return_value="c"), patch.object(motors_bus, "enter_pressed", enter_pressed),
          redirect_stdout(io.StringIO())):   # calibrate() prints LeRobot's live range table
        device.connect(calibrate=False)
        try:
            device.calibrate()
        except KeyboardInterrupt:
            pass
        finally:
            device.disconnect()


async def run_wizard(arm, servo_arm, cancel_in_ranges=False):
    session = CalibrationSession(OneArmRig(servo_arm), NoKinematics(), Path(arm.calibration_dir).parent.parent)
    await session.start(arm)
    assert session.phase == "middle", session.error
    await session.set_middle()
    while not servo_arm.sweep_done:
        await asyncio.sleep(SWEEP_POLL_S)
    if cancel_in_ranges:
        await session.cancel()
        return session
    await session.finish()
    await session.save()
    return session


class CalibrationParity(unittest.TestCase):
    def compare(self, kind, with_previous_file=False, interrupted=False):
        with tempfile.TemporaryDirectory() as terminal_root, tempfile.TemporaryDirectory() as wizard_root:
            terminal_arm, wizard_arm = bench_arm(kind, terminal_root), bench_arm(kind, wizard_root)
            if with_previous_file:
                seed_previous_file(terminal_arm)
                seed_previous_file(wizard_arm)
            terminal_servos, wizard_servos = pretend_arm(), pretend_arm()

            run_terminal(terminal_arm, terminal_servos, interrupt_ranges=interrupted)
            session = asyncio.run(run_wizard(wizard_arm, wizard_servos, cancel_in_ranges=interrupted))

            self.assertEqual(wizard_servos.writes, terminal_servos.writes, "servo writes differ")
            self.assertEqual(wizard_servos.registers, terminal_servos.registers, "final servo registers differ")
            self.assertEqual(wizard_arm.calibration_path.read_bytes(), terminal_arm.calibration_path.read_bytes(),
                             "calibration files differ")
            return session, json.loads(wizard_arm.calibration_path.read_text())

    def test_follower_with_previous_file(self):
        session, saved = self.compare("follower", with_previous_file=True)
        self.assertEqual(session.phase, "saved")
        self.assertTrue(session.readback_matches())
        self.assertEqual(set(saved), MOTORS)
        self.assertTrue(all(set(fields) == CALIBRATION_FIELDS for fields in saved.values()))
        self.assertEqual((saved["wrist_roll"]["range_min"], saved["wrist_roll"]["range_max"]), (0, 4095))

    def test_leader_without_file(self):
        session, saved = self.compare("leader")
        self.assertEqual(session.phase, "saved")
        self.assertTrue(session.readback_matches())

    def test_cancel_during_ranges_matches_ctrl_c(self):
        session, saved = self.compare("follower", with_previous_file=True, interrupted=True)
        self.assertEqual(session.phase, "cancelled")
        self.assertEqual(saved, PREVIOUS_FILE)


if __name__ == "__main__":
    unittest.main()
