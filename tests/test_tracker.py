from uav_tracker.config import TrackerConfig
from uav_tracker.tracker import ByteTrackTracker
from uav_tracker.types import Detection


def det(shift):
    return Detection((100.0 + shift, 100.0, 200.0 + shift, 200.0), 0.9)


def test_tracker_keeps_id_across_frames():
    tracker = ByteTrackTracker(TrackerConfig())
    frames = [tracker.update([det(5 * i)]) for i in range(5)]
    confirmed = [f for f in frames if f]
    assert len(confirmed) >= 4
    ids = {t.track_id for f in confirmed for t in f}
    assert len(ids) == 1
    assert confirmed[-1][0].xyxy[0] > 100.0


def test_tracker_empty_input():
    assert ByteTrackTracker(TrackerConfig()).update([]) == []
