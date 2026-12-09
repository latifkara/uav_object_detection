"""Send the latest velocity command to the vehicle at a fixed rate from a background thread."""

from __future__ import annotations

import logging
import threading

from uav_tracker.types import VelocityCommand
from uav_tracker.vehicle import Vehicle

log = logging.getLogger(__name__)


class CommandLoop:
    """The frame loop calls :meth:`set`; this thread keeps sending the latest command.

    A slow frame therefore never starves the vehicle of commands, and :meth:`stop` always
    finishes with a zero-velocity command unless told otherwise.
    """

    def __init__(self, vehicle: Vehicle, rate_hz: float) -> None:
        self._vehicle = vehicle
        self._period = 1.0 / rate_hz
        self._lock = threading.Lock()
        self._cmd = VelocityCommand.zero()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="command-loop", daemon=True)
        self._thread.start()

    def set(self, cmd: VelocityCommand) -> None:
        with self._lock:
            self._cmd = cmd

    def _send(self, cmd: VelocityCommand) -> None:
        try:
            self._vehicle.send_velocity(cmd)
        except Exception:
            log.exception("Sending velocity command failed")

    def _run(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                cmd = self._cmd
            self._send(cmd)
            self._stop.wait(self._period)

    def stop(self, send_zero: bool = True) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if send_zero:
            self._send(VelocityCommand.zero())
