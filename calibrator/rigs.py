"""
What a calibration runs against. RealRig: the arm's own serial port, released from Studio first. FakeRig
(CALIBRATOR_FAKE=1): pretend arms that keep their register files for the life of the server, and Studio untouched.
"""

from lerobot.motors import MotorCalibration

from calibrator import fake_bus
from calibrator.session import make_device
from calibrator.studio_link import FakeStudioLink, StudioLink, port_holders


class RealRig:
    def __init__(self):
        self.studio = StudioLink()

    def holders(self, arm):
        return port_holders(arm.port)

    def attach(self, device):
        """LeRobot opens the real port itself in connect()."""


class FakeRig:
    def __init__(self):
        self.studio = FakeStudioLink()
        self.arms_by_port = {}

    def holders(self, arm):
        return []

    def attach(self, device):
        seeds = fake_bus.seed_servos()
        arm = self.arms_by_port.get(device.bus.port)
        if arm is None:
            arm = self.arms_by_port[device.bus.port] = fake_bus.FakeServoArm(seeds, fake_bus.ScriptedMotion(seeds))
        fake_bus.install(device.bus, arm)


def seed_previous_file(arm, calibration_root):
    """Fake mode: give one arm a calibration file from its pretend servos' seed values, written by LeRobot's own
    _save_calibration, so the review step has a file to compare against."""
    device = make_device(arm, calibration_root)
    if device.calibration:
        return
    seeds = fake_bus.seed_servos()
    device.calibration = {
        motor: MotorCalibration(id=m.id, drive_mode=0, homing_offset=seeds[m.id].homing_offset,
                                range_min=seeds[m.id].range_min, range_max=seeds[m.id].range_max)
        for motor, m in device.bus.motors.items()
    }
    device._save_calibration()
