"""Per-frame processing and the main run loop."""

from __future__ import annotations

import logging
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from uav_tracker.config import AppConfig
from uav_tracker.controller import Controller
from uav_tracker.detector import Detector
from uav_tracker.lock_on import LockOnMonitor, LockStatus
from uav_tracker.overlay import draw_hud
from uav_tracker.selection import select_target
from uav_tracker.tracker import ByteTrackTracker
from uav_tracker.types import FrameSize, Track, VelocityCommand
from uav_tracker.vehicle import Vehicle
from uav_tracker.vehicle.command_loop import CommandLoop

log = logging.getLogger(__name__)
WINDOW = "uav-track"
EXIT_KEYS = {27, ord("q")}  # ESC, q
FPS_SMOOTHING = 0.9


@dataclass
class FrameResult:
    tracks: list[Track]
    target: Track | None
    status: LockStatus
    command: VelocityCommand


class Pipeline:
    """detect -> track -> select target -> lock-on -> velocity command."""

    def __init__(
        self,
        detector: Detector,
        tracker: ByteTrackTracker,
        monitor: LockOnMonitor,
        controller: Controller,
        config: AppConfig,
    ) -> None:
        self.detector = detector
        self.tracker = tracker
        self.monitor = monitor
        self.controller = controller
        self.config = config
        self._current_id: int | None = None
        self._last_seen_t: float | None = None
        self._last_command = VelocityCommand.zero()

    @property
    def lock_count(self) -> int:
        return self.monitor.lock_count

    def process(self, frame: np.ndarray, t: float) -> FrameResult:
        size = FrameSize(frame.shape[1], frame.shape[0])
        tracks = self.tracker.update(self.detector.detect(frame))
        target = select_target(
            tracks,
            self._current_id,
            self.monitor.excluded_ids(t),
            size,
            self.config.lock_on.min_size,
        )
        status = self.monitor.update(t, target, size)
        if status.just_locked:
            log.info("LOCKED target #%s (total locks: %d)", status.target_id, status.lock_count)

        if target is not None:
            self._current_id = target.track_id
            self._last_seen_t = t
            command = self.controller.compute(target, size)
            self._last_command = command
        else:
            command = self._lost_command(t)
        return FrameResult(tracks, target, status, command)

    def _lost_command(self, t: float) -> VelocityCommand:
        """Fade the last command to zero over ``lost_target_timeout_s``, then hover."""
        timeout = self.config.vehicle.lost_target_timeout_s
        if self._last_seen_t is None or t - self._last_seen_t >= timeout:
            return VelocityCommand.zero()
        k = 1.0 - (t - self._last_seen_t) / timeout
        c = self._last_command
        return VelocityCommand(c.vx * k, c.vy * k, c.vz * k, c.yaw_rate * k)


def _open_writer(path: Path, frame: np.ndarray, fps: float) -> cv2.VideoWriter:
    path.parent.mkdir(parents=True, exist_ok=True)
    h, w = frame.shape[:2]
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), float(fps), (w, h))
    if not writer.isOpened():
        raise OSError(f"Cannot write video to {path}")
    return writer


def run(
    pipeline: Pipeline,
    frames: Iterable[tuple[np.ndarray, float]],
    vehicle: Vehicle,
    rate_hz: float,
    display: bool = True,
    save_path: Path | None = None,
) -> int:
    """Process frames until they end, the user presses ESC/q, or Ctrl+C. Returns the lock count.

    The vehicle always receives a final zero-velocity command, whatever ends the loop.
    """
    loop = CommandLoop(vehicle, rate_hz)
    writer: cv2.VideoWriter | None = None
    fps = 0.0
    prev_tick: int | None = None
    loop.start()
    try:
        for frame, t in frames:
            result = pipeline.process(frame, t)
            loop.set(result.command)

            tick = cv2.getTickCount()
            if prev_tick is not None:
                inst = cv2.getTickFrequency() / max(1, tick - prev_tick)
                fps = inst if fps == 0 else FPS_SMOOTHING * fps + (1 - FPS_SMOOTHING) * inst
            prev_tick = tick
            draw_hud(
                frame,
                result.tracks,
                result.target,
                result.status,
                result.command,
                pipeline.config.lock_on,
                fps,
            )

            if save_path is not None:
                if writer is None:
                    writer = _open_writer(save_path, frame, pipeline.config.tracker.frame_rate)
                writer.write(frame)
            if display:
                cv2.imshow(WINDOW, frame)
                if cv2.waitKey(1) & 0xFF in EXIT_KEYS:
                    log.info("Stopped by user")
                    break
    except KeyboardInterrupt:
        log.info("Interrupted")
    finally:
        loop.stop(send_zero=True)
        if writer is not None:
            writer.release()
        if display:
            cv2.destroyAllWindows()
    return pipeline.lock_count
