"""Vehicle backends: a MAVLink (ArduCopter) link and a dry-run stand-in."""

from __future__ import annotations

from typing import Protocol

from uav_tracker.types import VelocityCommand


class Vehicle(Protocol):
    @property
    def mode(self) -> str: ...

    def send_velocity(self, cmd: VelocityCommand) -> bool:
        """Send a body-frame velocity command. Returns False if it was not sent."""
        ...

    def return_to_launch(self) -> None: ...

    def close(self) -> None: ...


def create_vehicle(spec: str) -> Vehicle:
    """``"dry-run"`` -> :class:`DryRunVehicle`; anything else is a MAVLink connection string."""
    if spec == "dry-run":
        from uav_tracker.vehicle.dry_run import DryRunVehicle

        return DryRunVehicle()
    from uav_tracker.vehicle.mavlink import MavlinkVehicle

    return MavlinkVehicle.connect(spec)
