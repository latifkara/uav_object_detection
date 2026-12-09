"""ArduCopter over MAVLink (pymavlink): body-frame velocity + yaw-rate commands in GUIDED mode."""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from typing import Any

from pymavlink import mavutil

from uav_tracker.types import VelocityCommand

log = logging.getLogger(__name__)
ml = mavutil.mavlink

# SET_POSITION_TARGET_LOCAL_NED type_mask: ignore position (bits 0-2), acceleration (6-8)
# and yaw (10); use velocity and yaw rate.
VELOCITY_YAW_RATE_MASK = 0b0000_0101_1100_0111
HEARTBEAT_TIMEOUT_S = 3.0
POSITION_STREAM_HZ = 5.0


class MavlinkVehicle:
    """Wraps a pymavlink connection. Commands are only sent in GUIDED mode with a live link."""

    def __init__(self, connection: Any, clock: Callable[[], float] = time.monotonic) -> None:
        self._conn = connection
        self._clock = clock
        self._mode = "UNKNOWN"
        self._armed = False
        self._relative_alt_m: float | None = None
        self._last_heartbeat: float | None = None
        self._blocked_reason: str | None = None
        self._running = threading.Event()
        self._receiver: threading.Thread | None = None

    # -- connection -------------------------------------------------------------------------
    @classmethod
    def connect(cls, address: str, timeout_s: float = 30.0) -> MavlinkVehicle:
        log.info("Connecting to %s ...", address)
        conn = mavutil.mavlink_connection(address)
        if conn.wait_heartbeat(timeout=timeout_s) is None:
            conn.close()
            raise ConnectionError(f"No heartbeat from {address} within {timeout_s:.0f} s")
        vehicle = cls(conn)
        vehicle.start()
        vehicle.request_position_stream()
        log.info("Connected (system %s)", conn.target_system)
        return vehicle

    def start(self) -> None:
        """Start the background thread that reads HEARTBEAT and position messages."""
        self._running.set()
        self._receiver = threading.Thread(target=self._receive, name="mavlink-rx", daemon=True)
        self._receiver.start()

    def _receive(self) -> None:
        while self._running.is_set():
            try:
                msg = self._conn.recv_match(
                    type=["HEARTBEAT", "GLOBAL_POSITION_INT"], blocking=True, timeout=0.5
                )
            except Exception:
                log.exception("MAVLink receive failed")
                time.sleep(0.5)
                continue
            if msg is not None:
                self.handle_message(msg)

    def handle_message(self, msg: Any) -> None:
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            if msg.type == ml.MAV_TYPE_GCS or msg.autopilot == ml.MAV_AUTOPILOT_INVALID:
                return  # heartbeats from ground stations, not the vehicle
            self._mode = mavutil.mode_string_v10(msg)
            self._armed = bool(msg.base_mode & ml.MAV_MODE_FLAG_SAFETY_ARMED)
            self._last_heartbeat = self._clock()
        elif kind == "GLOBAL_POSITION_INT":
            self._relative_alt_m = msg.relative_alt / 1000.0

    # -- state ------------------------------------------------------------------------------
    @property
    def mode(self) -> str:
        return self._mode

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def link_alive(self) -> bool:
        return (
            self._last_heartbeat is not None
            and self._clock() - self._last_heartbeat <= HEARTBEAT_TIMEOUT_S
        )

    # -- commands ---------------------------------------------------------------------------
    def send_velocity(self, cmd: VelocityCommand) -> bool:
        reason = None
        if not self.link_alive:
            reason = "MAVLink link lost (no heartbeat)"
        elif self._mode != "GUIDED":
            reason = f"vehicle is in {self._mode}, not GUIDED"
        if reason != self._blocked_reason:
            if reason:
                log.warning("Not sending velocity commands: %s", reason)
            else:
                log.info("Vehicle in GUIDED with a live link: sending velocity commands")
            self._blocked_reason = reason
        if reason:
            return False
        self._conn.mav.set_position_target_local_ned_send(
            0,
            self._conn.target_system,
            self._conn.target_component,
            ml.MAV_FRAME_BODY_OFFSET_NED,
            VELOCITY_YAW_RATE_MASK,
            0,
            0,
            0,
            cmd.vx,
            cmd.vy,
            cmd.vz,
            0,
            0,
            0,
            0,
            cmd.yaw_rate,
        )
        return True

    def arm_and_takeoff(self, altitude_m: float, timeout_s: float = 60.0) -> None:
        """Switch to GUIDED, arm, take off and wait until 95% of ``altitude_m`` is reached."""
        deadline = time.monotonic() + timeout_s
        log.info("Switching to GUIDED and arming")
        self._conn.set_mode("GUIDED")
        while not (self._mode == "GUIDED" and self._armed):
            if self._mode == "GUIDED" and hasattr(self._conn, "arducopter_arm"):
                self._conn.arducopter_arm()
            if time.monotonic() > deadline:
                raise TimeoutError("Vehicle did not reach GUIDED + armed in time")
            time.sleep(0.2)
        log.info("Taking off to %.1f m", altitude_m)
        self._conn.mav.command_long_send(
            self._conn.target_system,
            self._conn.target_component,
            ml.MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            altitude_m,
        )
        while (self._relative_alt_m or 0.0) < 0.95 * altitude_m:
            if time.monotonic() > deadline:
                raise TimeoutError(f"Did not reach {altitude_m:.1f} m in time")
            time.sleep(0.2)
        log.info("Reached %.1f m", self._relative_alt_m)

    def request_position_stream(self, rate_hz: float = POSITION_STREAM_HZ) -> None:
        """Ask the autopilot to send GLOBAL_POSITION_INT (needed for takeoff altitude).

        Behind MAVProxy the streams are usually on already; on a direct link they may not be.
        """
        self._conn.mav.command_long_send(
            self._conn.target_system,
            self._conn.target_component,
            ml.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            ml.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
            int(1_000_000 / rate_hz),
            0,
            0,
            0,
            0,
            0,
        )

    def land(self) -> None:
        log.info("Switching to LAND")
        self._conn.set_mode("LAND")

    def return_to_launch(self) -> None:
        log.info("Switching to RTL")
        self._conn.set_mode("RTL")

    def close(self) -> None:
        self._running.clear()
        if self._receiver is not None:
            self._receiver.join(timeout=2.0)
        self._conn.close()
