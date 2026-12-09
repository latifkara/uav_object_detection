import time

from uav_tracker.types import VelocityCommand
from uav_tracker.vehicle.command_loop import CommandLoop
from uav_tracker.vehicle.dry_run import DryRunVehicle


class FlakyVehicle(DryRunVehicle):
    def __init__(self):
        super().__init__()
        self.failed = False

    def send_velocity(self, cmd):
        if not self.failed:
            self.failed = True
            raise RuntimeError("boom")
        return super().send_velocity(cmd)


def test_command_loop_sends_latest_at_rate():
    vehicle = DryRunVehicle()
    loop = CommandLoop(vehicle, rate_hz=50)
    a, b = VelocityCommand(vx=1), VelocityCommand(vx=2)
    loop.start()
    loop.set(a)
    loop.set(b)
    time.sleep(0.1)
    loop.stop()
    assert b in vehicle.sent
    assert vehicle.sent[-1] == VelocityCommand.zero()
    assert len(vehicle.sent) >= 3


def test_command_loop_survives_vehicle_exception():
    vehicle = FlakyVehicle()
    loop = CommandLoop(vehicle, rate_hz=50)
    loop.start()
    loop.set(VelocityCommand(vx=1))
    time.sleep(0.1)
    loop.stop()
    assert vehicle.failed
    assert VelocityCommand(vx=1) in vehicle.sent


def test_stop_without_zero_and_without_start():
    vehicle = DryRunVehicle()
    CommandLoop(vehicle, rate_hz=10).stop(send_zero=False)
    assert vehicle.sent == []
