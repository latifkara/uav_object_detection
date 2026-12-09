import numpy as np

from uav_tracker.config import LockOnConfig
from uav_tracker.lock_on import LockState, LockStatus
from uav_tracker.overlay import draw_hud
from uav_tracker.types import Track, VelocityCommand


def test_draw_hud_returns_same_array_and_modifies_pixels():
    frame = np.zeros((720, 1280, 3), dtype=np.uint8)
    target = Track(3, (500, 200, 700, 400), 0.9)
    status = LockStatus(LockState.LOCKING, 3, 0.4, 2, False)
    out = draw_hud(
        frame, [target], target, status, VelocityCommand(1, 0, 0.2, 0.1), LockOnConfig(), 25.0
    )
    assert out is frame
    assert frame.any()


def test_draw_hud_handles_no_target():
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    status = LockStatus(LockState.SEARCHING, None, 0.0, 0, False)
    draw_hud(frame, [], None, status, VelocityCommand.zero(), LockOnConfig(), 0.0)
    assert frame.any()  # lock zone and text are still drawn
