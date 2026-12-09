"""A vehicle that only records commands: lets the pipeline run without a drone."""

from __future__ import annotations

import logging

from uav_tracker.types import VelocityCommand

log = logging.getLogger(__name__)


class DryRunVehicle:
    def __init__(self) -> None:
        self.sent: list[VelocityCommand] = []

    @property
    def mode(self) -> str:
        return "GUIDED"

    def send_velocity(self, cmd: VelocityCommand) -> bool:
        self.sent.append(cmd)
        return True

    def return_to_launch(self) -> None:
        log.info("dry-run: return to launch requested")

    def close(self) -> None:
        pass
