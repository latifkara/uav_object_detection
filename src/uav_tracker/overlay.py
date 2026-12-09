"""HUD drawn on top of each frame: zone, tracks, target, lock progress and command."""

from __future__ import annotations

from collections.abc import Sequence

import cv2
import numpy as np

from uav_tracker.config import LockOnConfig
from uav_tracker.geometry import center
from uav_tracker.lock_on import LockState, LockStatus
from uav_tracker.types import Track, VelocityCommand

# BGR colours
GREY = (160, 160, 160)
WHITE = (255, 255, 255)
ZONE = (255, 180, 0)
STATE_COLOURS = {
    LockState.SEARCHING: GREY,
    LockState.TRACKING: (0, 220, 255),  # yellow
    LockState.LOCKING: (0, 140, 255),  # orange
    LockState.LOCKED: (0, 0, 255),  # red
}
FONT = cv2.FONT_HERSHEY_SIMPLEX


def _pt(x: float, y: float) -> tuple[int, int]:
    return int(round(x)), int(round(y))


def _text(frame: np.ndarray, text: str, org: tuple[int, int], scale: float, colour, th: int):
    cv2.putText(frame, text, org, FONT, scale, (0, 0, 0), th + 2, cv2.LINE_AA)
    cv2.putText(frame, text, org, FONT, scale, colour, th, cv2.LINE_AA)


def draw_hud(
    frame: np.ndarray,
    tracks: Sequence[Track],
    target: Track | None,
    status: LockStatus,
    command: VelocityCommand,
    lock_cfg: LockOnConfig,
    fps: float,
) -> np.ndarray:
    """Draw the HUD in place and return the same array."""
    h, w = frame.shape[:2]
    th = max(1, h // 360)
    scale = 0.5 * th
    line = int(22 * th)

    # Lock zone
    zx, zy = lock_cfg.zone_x, lock_cfg.zone_y
    cv2.rectangle(frame, _pt(zx[0] * w, zy[0] * h), _pt(zx[1] * w, zy[1] * h), ZONE, th)

    # All tracks
    for t in tracks:
        x1, y1, x2, y2 = t.xyxy
        cv2.rectangle(frame, _pt(x1, y1), _pt(x2, y2), GREY, 1)
        _text(frame, f"#{t.track_id} {t.confidence:.2f}", _pt(x1, y1 - 4), scale * 0.8, GREY, 1)

    # Target
    colour = STATE_COLOURS[status.state]
    if target is not None:
        x1, y1, x2, y2 = target.xyxy
        cv2.rectangle(frame, _pt(x1, y1), _pt(x2, y2), colour, th + 1)
        cx, cy = center(target.xyxy)
        cv2.arrowedLine(frame, _pt(w / 2, h / 2), _pt(cx, cy), WHITE, th, tipLength=0.05)
        if status.state is LockState.LOCKING:
            bar_y = int(y2) + 4 * th
            cv2.rectangle(frame, _pt(x1, bar_y), _pt(x2, bar_y + 4 * th), GREY, 1)
            fill = x1 + (x2 - x1) * status.progress
            cv2.rectangle(frame, _pt(x1, bar_y), _pt(fill, bar_y + 4 * th), colour, -1)

    # Centre cross
    c = _pt(w / 2, h / 2)
    cv2.drawMarker(frame, c, WHITE, cv2.MARKER_CROSS, 12 * th, th)

    # Status block (top-left)
    state = status.state.value.upper()
    if status.state is LockState.LOCKING:
        state += f" {status.progress * lock_cfg.duration_s:4.1f}/{lock_cfg.duration_s:.0f}s"
    _text(frame, state, (10, line), scale, colour, th)
    _text(frame, f"Locks: {status.lock_count}", (10, 2 * line), scale, WHITE, th)
    _text(frame, f"FPS: {fps:.1f}", (10, 3 * line), scale, WHITE, th)

    # Command readout (bottom-left)
    cmd = (
        f"vx {command.vx:+.2f}  vy {command.vy:+.2f}  vz {command.vz:+.2f} m/s  "
        f"yaw {command.yaw_rate:+.2f} rad/s"
    )
    _text(frame, cmd, (10, h - line // 2), scale * 0.9, WHITE, th)
    return frame
