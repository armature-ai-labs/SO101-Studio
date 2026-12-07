"""
One LeRobot calibration, driven from the web instead of stdin.

`lerobot-calibrate` (scripts/lerobot_calibrate.py) builds the device from its config, calls connect(calibrate=False),
then calibrate(), and disconnect() in a finally. calibrate() (SOFollower / SOLeader in the Hiwonder fork) blocks on
two Enter presses, so this module calls the helpers it calls, in its order, on the same objects:

    disable_torque, Operating_Mode=POSITION      (after the terminal's "type 'c' to run calibration")
    Enter 1 -> bus.set_half_turn_homings()
    Enter 2 -> bus.record_ranges_of_motion(all but wrist_roll) returns; wrist_roll gets 0..4095
    bus.write_calibration(calibration), _save_calibration(), disconnect()

Every bus call runs on one worker thread, so nothing ever talks over LeRobot on the bus.
"""

import asyncio
import logging
import threading
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
from dataclasses import asdict
from unittest.mock import patch

from lerobot.motors import MotorCalibration
from lerobot.motors import motors_bus
from lerobot.motors.feetech import OperatingMode
from lerobot.robots import make_robot_from_config
from lerobot.robots.so_follower import SO101FollowerConfig
from lerobot.teleoperators import make_teleoperator_from_config
from lerobot.teleoperators.so_leader import SO101LeaderConfig

from calibrator.arms import calibration_dir

log = logging.getLogger("calibrator.session")

FULL_TURN_MOTOR = "wrist_roll"        # calibrate(): no range is recorded for it ...
FULL_TURN_RANGE = (0, 4095)           # ... and these are written instead
# Studio's 3D convention (mujoco_env/so100_env.py ticks_to_mujoco_qpos), which is also LeRobot's "middle of the range"
# pose: base forward, upper arm upright, forearm level, wrist straight, roll centred, gripper about half open
# (Studio draws 1650..2650 as closed..open; 2048 is where a LeRobot-calibrated gripper reads its middle).
MIDDLE_POSE_TICKS = dict.fromkeys(range(1, 7), 2048)
CENTRED_TICKS = 2047                  # every present position right after set_half_turn_homings: int((4096 - 1) / 2)
LIVE_PERIOD_S = 0.05
RELEASE_WAIT_S = 2.0                  # Studio closes the port inside its /api/disconnect reply; this is slack
RELEASE_POLL_S = 0.1

ACTIVE_PHASES = ("opening", "middle", "range", "review")
LIMP = "Torque off: the arm is limp until the calibration ends."
CLOSED = "Torque off on every servo and the port closed, as LeRobot's disconnect() leaves them."
UNTOUCHED_CALIBRATION = ("The servos keep their previous homing offsets and limits. LeRobot's connect() rewrote "
                         "only its settings (return delay, acceleration, operating mode{follower}).")
HALF_WRITTEN_CALIBRATION = ("The servos now hold the new homing offsets with limits reset to 0-4095 "
                            "(set_half_turn_homings), and the calibration file is unchanged: calibrate again before use.")


class StepRefused(Exception):
    """The request doesn't fit the current step; nothing was sent to the arm."""


def make_device(arm, calibration_root):
    """The device lerobot-calibrate builds for --robot.type=so101_follower / --teleop.type=so101_leader.
    calibration_root None keeps LeRobot's default directory."""
    directory = calibration_dir(arm.kind, calibration_root) if calibration_root else None
    if arm.kind == "follower":
        return make_robot_from_config(SO101FollowerConfig(port=arm.port, id=arm.lerobot_id, calibration_dir=directory))
    return make_teleoperator_from_config(SO101LeaderConfig(port=arm.port, id=arm.lerobot_id, calibration_dir=directory))


def as_json(calibration):
    return {motor: asdict(cal) for motor, cal in calibration.items()} if calibration else None


class CalibrationSession:
    def __init__(self, rig, kinematics, calibration_root=None):
        self.rig, self.kinematics, self.calibration_root = rig, kinematics, calibration_root
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="lerobot-bus")
        self.arm = None
        self.studio = None
        self.clear()

    def clear(self):
        self.phase = "idle"
        self.device = None
        self.message = self.error = None
        self.servo_state = None
        self.file_before = self.servo_before = None
        self.positions, self.transforms = {}, None
        self.homing_offsets = self.expected = None
        self.seen = {}
        self.calibration = self.readback = self.saved_path = None
        self.live_task = self.recording = self.stop_recording = None

    @property
    def active(self):
        return self.phase in ACTIVE_PHASES

    async def on_bus(self, fn, *args):
        return await asyncio.get_running_loop().run_in_executor(self.executor, fn, *args)

    def require(self, phase):
        if self.phase != phase:
            raise StepRefused(f"That step isn't available now (current step: {self.phase}).")

    # ---- Step 2: release from Studio, open, torque off ----

    async def start(self, arm):
        if self.active:
            raise StepRefused(f"{self.arm.label} is being calibrated; finish or cancel it first.")
        if not arm.port:
            raise StepRefused(f"{arm.label} has no board assigned in Studio's Settings.")
        self.clear()
        self.arm, self.phase = arm, "opening"
        reply = await self.rig.studio.release(arm)
        self.studio = {"released": reply.reached and reply.success, "message": reply.message}
        if not reply.success:
            return await self.end("error", f"Studio would not release the {arm.label}: {reply.message} Nothing was written.")
        holders = await self.wait_until_free(arm)
        if holders:
            return await self.end("error", f"{arm.board} is busy: it is open in {', '.join(holders)}. "
                                           "Close it there and try again. Nothing was written.")
        try:
            self.device = make_device(arm, self.calibration_root)
            self.rig.attach(self.device)
        except Exception as e:   # e.g. an unreadable calibration file; nothing was opened
            log.exception("Building the LeRobot device for %s failed", arm.label)
            return await self.end("error", f"LeRobot could not set up the {arm.label}: {e}")
        self.file_before = as_json(self.device.calibration)   # Robot.__init__ loaded the file if there is one
        try:
            self.servo_before = as_json(await self.on_bus(self.open_and_relax))
        except Exception as e:   # surfaced on screen; the port is closed below
            log.exception("Opening %s failed", arm.port)
            return await self.end("error", f"Could not open the {arm.label} on {arm.board}: {e}")
        self.phase, self.servo_state = "middle", LIMP
        self.live_task = asyncio.create_task(self.live_loop())

    async def wait_until_free(self, arm):
        loop = asyncio.get_running_loop()
        deadline = loop.time() + RELEASE_WAIT_S
        holders = await asyncio.to_thread(self.rig.holders, arm)
        while holders and loop.time() < deadline:
            await asyncio.sleep(RELEASE_POLL_S)
            holders = await asyncio.to_thread(self.rig.holders, arm)
        return holders

    def open_and_relax(self):
        """lerobot-calibrate's connect(calibrate=False), then calibrate() up to its first Enter. Bus thread."""
        device = self.device
        device.connect(calibrate=False)   # bus.connect() then configure(): the follower's torque is on briefly here
        log.info("Running calibration of %s", device)
        device.bus.disable_torque()
        for motor in device.bus.motors:
            device.bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)
        return device.bus.read_calibration()

    # ---- Step 3: middle pose ----

    async def set_middle(self):
        """The first Enter."""
        self.require("middle")
        await self.stop_live()
        try:
            self.homing_offsets = await self.on_bus(self.device.bus.set_half_turn_homings)
        except Exception as e:
            log.exception("set_half_turn_homings failed")
            return await self.end("error", f"Setting the middle failed: {e}")
        self.expected = self.expected_windows()
        self.seen = {}
        self.stop_recording = threading.Event()
        self.recording = asyncio.wrap_future(self.executor.submit(self.record_ranges))
        self.phase = "range"
        self.live_task = asyncio.create_task(self.live_loop())

    def expected_windows(self):
        """Each joint's previous Min/Max_Position_Limit moved into the new homing frame
        (present = encoder - homing, so new = old + old_homing - new_homing). None where the servo had no limits."""
        windows = {}
        for motor, before in self.servo_before.items():
            low, high = before["range_min"], before["range_max"]
            if motor == FULL_TURN_MOTOR or low >= high or (low, high) == FULL_TURN_RANGE:
                windows[motor] = None
                continue
            shift = before["homing_offset"] - self.homing_offsets[motor]
            windows[motor] = [low + shift, high + shift]
        return windows

    # ---- Step 4: range of motion ----

    def record_ranges(self):
        """LeRobot's own record_ranges_of_motion, with its stdin Enter check answered by the Finish button and each of
        its reads copied out for the live view. Bus thread; returns (mins, maxes) like the terminal."""
        bus = self.device.bus
        motors = [motor for motor in bus.motors if motor != FULL_TURN_MOTOR]
        sync_read = bus.sync_read

        def observed(*args, **kwargs):
            values = sync_read(*args, **kwargs)
            seen = dict(self.seen)
            for motor, ticks in values.items():
                low, high = seen.get(motor, (ticks, ticks))
                seen[motor] = [min(low, ticks), max(high, ticks)]
            self.seen = seen   # replaced whole, never mutated: the event loop serialises it concurrently
            self.positions = {**values, FULL_TURN_MOTOR: CENTRED_TICKS}   # wrist roll isn't read while recording
            return values

        with patch.object(motors_bus, "enter_pressed", self.stop_recording.is_set), patch.object(bus, "sync_read", observed):
            return bus.record_ranges_of_motion(motors, display_values=False)

    async def finish(self):
        """The second Enter."""
        self.require("range")
        still = [motor for motor, (low, high) in self.seen.items() if low == high]
        if still or not self.seen:
            raise StepRefused(f"Move {', '.join(still) or 'the joints'} first: LeRobot rejects a joint whose min equals its max.")
        self.stop_recording.set()
        await self.stop_live()
        try:
            mins, maxes = await self.recording
        except Exception as e:
            log.exception("record_ranges_of_motion failed")
            return await self.end("error", f"Recording the ranges failed: {e}")
        mins[FULL_TURN_MOTOR], maxes[FULL_TURN_MOTOR] = FULL_TURN_RANGE
        self.calibration = {
            motor: MotorCalibration(id=m.id, drive_mode=0, homing_offset=self.homing_offsets[motor],
                                    range_min=mins[motor], range_max=maxes[motor])
            for motor, m in self.device.bus.motors.items()
        }
        self.phase = "review"

    # ---- Step 5: save ----

    async def save(self):
        self.require("review")
        try:
            self.readback = as_json(await self.on_bus(self.write_and_save))
        except Exception as e:
            log.exception("Saving the calibration failed")
            return await self.end("error", f"Saving failed: {e}")
        self.saved_path = str(self.device.calibration_fpath)
        log.info("Calibration of %s saved to %s", self.arm.label, self.saved_path)
        await self.end("saved", "Calibration saved." if self.readback_matches() else
                       "Saved, but the servos read back different values: see the table.")

    def write_and_save(self):
        """The end of calibrate(), then a read-back. Bus thread."""
        device = self.device
        device.calibration = self.calibration
        device.bus.write_calibration(device.calibration)
        device._save_calibration()
        return device.bus.read_calibration()

    def readback_matches(self):
        return self.readback == as_json(self.calibration)

    # ---- Ending: save, cancel or error all close the port the way lerobot-calibrate's finally does ----

    async def cancel(self):
        if self.phase not in ("middle", "range", "review"):
            raise StepRefused("Nothing to cancel.")
        await self.end("cancelled", "Calibration cancelled.")

    async def end(self, phase, message):
        if self.stop_recording:
            self.stop_recording.set()
        await self.stop_live()
        if self.recording:
            with suppress(Exception):   # a joint that never moved makes LeRobot raise; the outcome is reported below
                await self.recording
        was_open = bool(self.device and self.device.is_connected)
        if was_open:
            try:
                await self.on_bus(self.device.disconnect)
            except Exception:
                log.exception("disconnect() failed on %s", self.arm.port)
                message += " Closing the port failed too: unplug the board's USB to be sure."
        self.servo_state = self.servo_state_after(phase, was_open)
        self.phase = phase
        self.error = message if phase == "error" else None
        self.message = None if phase == "error" else message

    def servo_state_after(self, phase, was_open):
        if phase == "saved":
            return CLOSED
        if not was_open:
            return None
        if self.homing_offsets is not None:
            return f"{CLOSED} {HALF_WRITTEN_CALIBRATION}"
        follower_note = ", follower PID and gripper limits" if self.arm.kind == "follower" else ""
        return f"{CLOSED} {UNTOUCHED_CALIBRATION.format(follower=follower_note)}"

    async def stop_live(self):
        task, self.live_task = self.live_task, None
        if task is None or task is asyncio.current_task():
            return
        task.cancel()
        with suppress(asyncio.CancelledError):
            await task

    def read_present_positions(self):
        """Raw ticks, as record_ranges_of_motion reads them. Bus thread."""
        return self.device.bus.sync_read("Present_Position", normalize=False)

    async def live_loop(self):
        try:
            while True:
                if self.phase == "middle":
                    self.positions = await self.on_bus(self.read_present_positions)
                ticks = {str(self.device.bus.motors[m].id): v for m, v in self.positions.items()}
                self.transforms = await self.kinematics.transforms(ticks) if ticks else None
                await asyncio.sleep(LIVE_PERIOD_S)
        except asyncio.CancelledError:
            raise
        except Exception as e:
            log.exception("Reading the arm failed")
            self.live_task = None
            await self.end("error", f"Lost the arm: {e}")

    async def reconnect_studio(self):
        if self.active or self.arm is None:
            raise StepRefused("Finish or cancel the calibration first.")
        reply = await self.rig.studio.reconnect(self.arm)
        self.studio = {**(self.studio or {}), "reconnected": reply.success, "message": reply.message}
        return reply

    def snapshot(self):
        return {
            "phase": self.phase,
            "arm": self.arm.to_json() if self.arm else None,
            "message": self.message,
            "error": self.error,
            "servo_state": self.servo_state,
            "studio": self.studio,
            "motor_ids": {m: motor.id for m, motor in self.device.bus.motors.items()} if self.device else None,
            "positions": self.positions,
            "transforms": self.transforms,
            "servo_before": self.servo_before,
            "file_before": self.file_before,
            "homing_offsets": self.homing_offsets,
            "expected": self.expected,
            "seen": self.seen,
            "full_turn_motor": FULL_TURN_MOTOR,
            "calibration": as_json(self.calibration),
            "readback": self.readback,
            "readback_ok": self.readback_matches() if self.readback else None,
            "saved_path": self.saved_path,
        }
