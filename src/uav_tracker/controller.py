"""Proportional controller: pixel error of the target -> body-frame velocity command."""

from __future__ import annotations

from uav_tracker.config import ControllerConfig
from uav_tracker.geometry import normalized_offset, size_fraction
from uav_tracker.types import FrameSize, Track, VelocityCommand


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class Controller:
    """Forward-looking camera assumed.

    * horizontal offset -> yaw rate (target on the right -> turn clockwise)
    * vertical offset   -> vertical speed (target below -> descend; NED z is down)
    * box height vs ``target_size`` -> forward speed (small target -> move closer)
    """

    def __init__(self, config: ControllerConfig) -> None:
        self._cfg = config

    def _dz(self, error: float) -> float:
        return 0.0 if abs(error) < self._cfg.deadband else error

    def compute(self, target: Track | None, frame: FrameSize) -> VelocityCommand:
        if target is None:
            return VelocityCommand.zero()
        cfg = self._cfg
        ex, ey = normalized_offset(target.xyxy, frame)
        _, h_frac = size_fraction(target.xyxy, frame)
        return VelocityCommand(
            vx=_clamp(cfg.forward_gain * self._dz(cfg.target_size - h_frac), cfg.max_forward),
            vy=0.0,
            vz=_clamp(cfg.vz_gain * self._dz(ey), cfg.max_vz),
            yaw_rate=_clamp(cfg.yaw_gain * self._dz(ex), cfg.max_yaw_rate),
        )
