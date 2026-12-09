"""Plain data types shared across the pipeline. Boxes are pixel ``(x1, y1, x2, y2)``."""

from __future__ import annotations

from dataclasses import dataclass

Box = tuple[float, float, float, float]


@dataclass(frozen=True)
class FrameSize:
    width: int
    height: int


@dataclass(frozen=True)
class Detection:
    xyxy: Box
    confidence: float
    class_id: int = 0


@dataclass(frozen=True)
class Track:
    track_id: int
    xyxy: Box
    confidence: float


@dataclass(frozen=True)
class VelocityCommand:
    """Body-frame (NED) velocity: vx forward, vy right, vz down (m/s), yaw_rate cw (rad/s)."""

    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0

    @classmethod
    def zero(cls) -> VelocityCommand:
        return cls()
