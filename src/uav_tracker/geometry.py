"""Box helpers. All functions take pixel ``(x1, y1, x2, y2)`` boxes."""

from __future__ import annotations

from uav_tracker.types import Box, FrameSize


def center(xyxy: Box) -> tuple[float, float]:
    x1, y1, x2, y2 = xyxy
    return (x1 + x2) / 2.0, (y1 + y2) / 2.0


def size_fraction(xyxy: Box, frame: FrameSize) -> tuple[float, float]:
    """Box width and height as fractions of the frame width and height."""
    x1, y1, x2, y2 = xyxy
    return (x2 - x1) / frame.width, (y2 - y1) / frame.height


def inside_zone(
    xyxy: Box,
    frame: FrameSize,
    zone_x: tuple[float, float],
    zone_y: tuple[float, float],
) -> bool:
    """True when the whole box lies inside the zone given as frame fractions."""
    x1, y1, x2, y2 = xyxy
    return (
        x1 >= zone_x[0] * frame.width
        and x2 <= zone_x[1] * frame.width
        and y1 >= zone_y[0] * frame.height
        and y2 <= zone_y[1] * frame.height
    )


def normalized_offset(xyxy: Box, frame: FrameSize) -> tuple[float, float]:
    """Offset of the box centre from the frame centre in [-1, 1]; +x right, +y down."""
    cx, cy = center(xyxy)
    half_w, half_h = frame.width / 2.0, frame.height / 2.0
    return (cx - half_w) / half_w, (cy - half_h) / half_h
