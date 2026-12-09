import pytest

from uav_tracker.config import LockOnConfig
from uav_tracker.lock_on import LockOnMonitor, LockState
from uav_tracker.types import FrameSize, Track

FRAME = FrameSize(1280, 720)
VALID = (500, 200, 700, 400)
OUT_OF_ZONE = (50, 200, 250, 400)
DT = 0.1


def times(start, end):
    """Timestamps start..end inclusive in 0.1 s steps, computed without float drift."""
    first, last = round(start * 10), round(end * 10)
    return [i / 10 for i in range(first, last + 1)]


def feed(monitor, ts, box, track_id=1, frame=FRAME):
    out = []
    for t in ts:
        target = None if box is None else Track(track_id, box, 0.9)
        out.append((t, monitor.update(t, target, frame)))
    return out


def lock_times(results):
    return [t for t, s in results if s.just_locked]


def test_locks_after_10s_continuous():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 10.0), VALID)
    assert lock_times(res) == [10.0]
    assert m.lock_count == 1
    assert res[-1][1].state is LockState.LOCKED
    assert res[-1][1].target_id == 1


def test_no_lock_at_9_9s():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 9.9), VALID)
    assert m.lock_count == 0
    assert res[-1][1].state is LockState.LOCKING
    assert res[-1][1].progress == pytest.approx(0.99)


def test_short_dropout_within_grace_keeps_timer():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 5.0), VALID)
    gap = feed(m, times(5.1, 5.4), None)
    assert all(s.state is LockState.LOCKING for _, s in gap)
    res += gap + feed(m, times(5.5, 10.5), VALID)
    assert lock_times(res) == [10.0]


def test_long_dropout_resets_timer():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 5.0), VALID)
    res += feed(m, times(5.1, 5.5), None)
    res += feed(m, times(5.6, 16.0), VALID)
    assert lock_times(res) == [15.6]


def test_leaving_zone_beyond_grace_resets():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 5.0), VALID)
    res += feed(m, times(5.1, 5.5), OUT_OF_ZONE)
    res += feed(m, times(5.6, 16.0), VALID)
    assert lock_times(res) == [15.6]


def test_id_change_resets_timer():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 6.0), VALID, track_id=1)
    res += feed(m, times(6.1, 16.5), VALID, track_id=2)
    assert lock_times(res) == [16.1]


def test_too_small_target_never_locks():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 15.0), (600, 300, 640, 330))
    assert m.lock_count == 0
    assert all(s.state is LockState.TRACKING for _, s in res)


def test_locked_id_excluded_during_cooldown():
    m = LockOnMonitor(LockOnConfig())
    feed(m, times(0, 10.0), VALID)
    assert 1 in m.excluded_ids(10.5)
    assert 1 not in m.excluded_ids(20.1)
    res = feed(m, times(11.0, 19.9), VALID)
    assert all(s.state is LockState.TRACKING for _, s in res)
    assert m.lock_count == 1


def test_relock_same_target_after_cooldown():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 31.0), VALID)
    assert lock_times(res) == [10.0, 30.0]
    assert m.lock_count == 2


def test_other_target_can_lock_during_cooldown():
    m = LockOnMonitor(LockOnConfig())
    feed(m, times(0, 10.0), VALID, track_id=1)
    res = feed(m, times(10.1, 20.5), VALID, track_id=2)
    assert lock_times(res) == [20.1]


def test_searching_when_no_target():
    m = LockOnMonitor(LockOnConfig())
    status = m.update(0.0, None, FRAME)
    assert status.state is LockState.SEARCHING
    assert status.progress == 0.0
    assert status.target_id is None


def test_scales_with_resolution():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 10.0), (750, 300, 1050, 600), frame=FrameSize(1920, 1080))
    assert lock_times(res) == [10.0]


def test_brief_zone_exit_resets_timer():
    # Grace covers detection dropouts only; a visible target leaving the zone resets at once.
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 5.0), VALID)
    res += feed(m, times(5.1, 5.2), OUT_OF_ZONE)
    res += feed(m, times(5.3, 16.0), VALID)
    assert lock_times(res) == [15.3]


def test_lock_never_completes_outside_zone():
    m = LockOnMonitor(LockOnConfig())
    res = feed(m, times(0, 9.9), VALID)
    res += feed(m, times(10.0, 10.2), OUT_OF_ZONE)
    assert lock_times(res) == []
    assert res[-1][1].state is LockState.TRACKING
