import pytest

from tests.helpers import write_video
from uav_tracker.sources import SourceError, open_source


def test_open_source_file_yields_frames_with_video_time(tmp_path):
    video = write_video(tmp_path / "v.mp4", n_frames=10, fps=25.0)
    items = list(open_source(str(video)))
    assert len(items) == 10
    ts = [t for _, t in items]
    assert ts[0] == pytest.approx(0.0)
    assert all(b - a == pytest.approx(0.04, abs=1e-3) for a, b in zip(ts, ts[1:], strict=False))
    assert items[0][0].shape == (240, 320, 3)


def test_open_source_missing_file_raises(tmp_path):
    with pytest.raises(SourceError):
        open_source(str(tmp_path / "missing.mp4"))
