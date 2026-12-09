import pytest

from uav_tracker.geometry import center, inside_zone, normalized_offset, size_fraction
from uav_tracker.types import FrameSize

FRAME = FrameSize(1920, 1080)
ZX, ZY = (0.25, 0.75), (0.05, 0.90)


def test_inside_zone_requires_whole_box():
    assert inside_zone((500, 100, 900, 500), FRAME, ZX, ZY)
    assert not inside_zone((400, 100, 900, 500), FRAME, ZX, ZY)


def test_inside_zone_scales_with_portrait_frame():
    frame = FrameSize(720, 1280)
    assert inside_zone((200, 100, 500, 400), frame, ZX, ZY)
    assert not inside_zone((100, 100, 500, 400), frame, ZX, ZY)


def test_normalized_offset():
    assert normalized_offset((1340, 440, 1540, 640), FRAME) == pytest.approx((0.5, 0.0))
    assert normalized_offset((860, 980, 1060, 1180), FRAME) == pytest.approx((0.0, 1.0))


def test_size_fraction():
    assert size_fraction((0, 0, 192, 54), FRAME) == pytest.approx((0.1, 0.05))


def test_center():
    assert center((0, 0, 10, 20)) == (5.0, 10.0)
