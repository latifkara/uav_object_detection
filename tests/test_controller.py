import pytest

from uav_tracker.config import ControllerConfig
from uav_tracker.controller import Controller
from uav_tracker.types import FrameSize, Track, VelocityCommand

FRAME = FrameSize(1280, 720)


def box(cx, cy, h, w=None):
    w = h if w is None else w
    return Track(1, (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2), 0.9)


def test_none_target_gives_zero():
    assert Controller(ControllerConfig()).compute(None, FRAME) == VelocityCommand.zero()


def test_centered_target_at_desired_size_gives_zero():
    cmd = Controller(ControllerConfig()).compute(box(640, 360, 108), FRAME)
    assert cmd == VelocityCommand.zero()


def test_target_right_yaws_clockwise():
    cmd = Controller(ControllerConfig()).compute(box(960, 360, 108), FRAME)
    assert cmd.yaw_rate == pytest.approx(0.5)
    assert cmd.vy == 0.0


def test_target_left_yaws_counter_clockwise():
    assert Controller(ControllerConfig()).compute(box(320, 360, 108), FRAME).yaw_rate < 0


def test_target_below_descends():
    assert Controller(ControllerConfig()).compute(box(640, 540, 108), FRAME).vz > 0


def test_target_above_climbs():
    assert Controller(ControllerConfig()).compute(box(640, 180, 108), FRAME).vz < 0


def test_small_target_moves_forward_and_big_backward():
    ctrl = Controller(ControllerConfig())
    assert ctrl.compute(box(640, 360, 0.05 * 720), FRAME).vx > 0
    assert ctrl.compute(box(640, 360, 0.4 * 720), FRAME).vx < 0


def test_outputs_are_clamped():
    cfg = ControllerConfig(yaw_gain=10, vz_gain=10, forward_gain=100)
    cmd = Controller(cfg).compute(box(1270, 710, 10), FRAME)
    assert cmd.yaw_rate == cfg.max_yaw_rate
    assert cmd.vz == cfg.max_vz
    assert cmd.vx == cfg.max_forward


def test_deadband():
    # ex = 0.03 < deadband 0.05
    cmd = Controller(ControllerConfig()).compute(box(640 + 0.03 * 640, 360, 108), FRAME)
    assert cmd.yaw_rate == 0.0


def test_same_relative_box_same_command_across_resolutions():
    ctrl = Controller(ControllerConfig())
    small = ctrl.compute(Track(1, (400, 100, 480, 160), 0.9), FrameSize(640, 480))
    big = ctrl.compute(Track(1, (1200, 300, 1440, 480), 0.9), FrameSize(1920, 1440))
    assert small.vx == pytest.approx(big.vx)
    assert small.vz == pytest.approx(big.vz)
    assert small.yaw_rate == pytest.approx(big.yaw_rate)
