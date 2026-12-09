from uav_tracker.selection import select_target
from uav_tracker.types import FrameSize, Track

FRAME = FrameSize(1920, 1080)
MIN = 0.05


def track(tid, cx, cy, w=200, h=150):
    return Track(tid, (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2), 0.9)


def test_keeps_current_target():
    tracks = [track(7, 300, 300), track(9, 960, 540)]
    assert select_target(tracks, 7, set(), FRAME, MIN).track_id == 7


def test_picks_closest_to_center_when_no_current():
    tracks = [track(1, 300, 300), track(2, 1000, 560), track(3, 1700, 900)]
    assert select_target(tracks, None, set(), FRAME, MIN).track_id == 2


def test_ignores_too_small():
    assert select_target([track(1, 960, 540, 10, 10)], None, set(), FRAME, MIN) is None


def test_switches_away_from_excluded():
    tracks = [track(7, 960, 540), track(9, 300, 300)]
    assert select_target(tracks, 7, {7}, FRAME, MIN).track_id == 9


def test_follows_excluded_when_no_alternative():
    assert select_target([track(7, 960, 540)], 7, {7}, FRAME, MIN).track_id == 7


def test_does_not_pick_excluded_new_target():
    assert select_target([track(7, 960, 540)], None, {7}, FRAME, MIN) is None


def test_empty_tracks_returns_none():
    assert select_target([], 7, set(), FRAME, MIN) is None
