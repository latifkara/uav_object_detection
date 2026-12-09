"""Choose the single target to follow among the current tracks."""

from __future__ import annotations

import math
from collections.abc import Collection, Sequence

from uav_tracker.geometry import normalized_offset, size_fraction
from uav_tracker.types import FrameSize, Track


def select_target(
    tracks: Sequence[Track],
    current_id: int | None,
    excluded_ids: Collection[int],
    frame: FrameSize,
    min_size: float,
) -> Track | None:
    """Keep the current target if possible, else pick the best new one.

    1. The current target, if present and not excluded.
    2. The non-excluded, large-enough track closest to the frame centre.
    3. The current target even if excluded (keep following it; it just cannot lock).
    4. None.
    """
    current = next((t for t in tracks if t.track_id == current_id), None)
    if current is not None and current.track_id not in excluded_ids:
        return current

    candidates = [
        t
        for t in tracks
        if t.track_id not in excluded_ids and max(size_fraction(t.xyxy, frame)) >= min_size
    ]
    if candidates:
        return min(candidates, key=lambda t: math.hypot(*normalized_offset(t.xyxy, frame)))
    return current
