import numpy as np
import pytest

from uav_tracker.config import load_config
from uav_tracker.controller import Controller
from uav_tracker.lock_on import LockOnMonitor
from uav_tracker.pipeline import Pipeline, run
from uav_tracker.tracker import ByteTrackTracker
from uav_tracker.types import Detection, VelocityCommand
from uav_tracker.vehicle.dry_run import DryRunVehicle

FRAME = np.zeros((720, 1280, 3), dtype=np.uint8)
CENTRED = (500, 200, 700, 400)
OFF_CENTRE = (800, 200, 1000, 400)


class FakeDetector:
    """Returns ``box`` while ``active(t)`` is true; time is fed through ``now``."""

    def __init__(self, box, active=lambda t: True):
        self.box, self.active, self.now = box, active, 0.0

    def detect(self, frame):
        return [Detection(self.box, 0.9)] if self.active(self.now) else []


def make_pipeline(detector):
    cfg = load_config(None)
    return Pipeline(
        detector,
        ByteTrackTracker(cfg.tracker),
        LockOnMonitor(cfg.lock_on),
        Controller(cfg.controller),
        cfg,
    )


def drive(pipeline, detector, ts):
    results = []
    for t in ts:
        detector.now = t
        results.append(pipeline.process(FRAME, t))
    return results


def test_pipeline_locks_with_fake_detector():
    det = FakeDetector(CENTRED)
    p = make_pipeline(det)
    results = drive(p, det, [i / 10 for i in range(111)])
    assert sum(r.status.just_locked for r in results) == 1
    assert p.lock_count == 1


def test_pipeline_zero_command_after_lost_timeout():
    det = FakeDetector(OFF_CENTRE, active=lambda t: t <= 1.0)
    p = make_pipeline(det)
    results = drive(p, det, [i / 10 for i in range(26)])
    seen = results[10].command  # t = 1.0
    decayed = results[15].command  # t = 1.5, half of the 1 s timeout
    assert seen.yaw_rate > 0
    assert decayed.yaw_rate == pytest.approx(seen.yaw_rate * 0.5, rel=1e-6)
    assert results[-1].command == VelocityCommand.zero()


def _frames(n, fail_after=None):
    for i in range(n):
        if fail_after is not None and i == fail_after:
            raise RuntimeError("camera unplugged")
        yield FRAME.copy(), i / 10


def test_run_sends_zero_on_end_of_frames():
    vehicle = DryRunVehicle()
    det = FakeDetector(OFF_CENTRE)
    lock_count = run(make_pipeline(det), _frames(20), vehicle, rate_hz=50, display=False)
    assert lock_count == 0
    assert vehicle.sent[-1] == VelocityCommand.zero()


def test_run_sends_zero_when_source_raises_midway():
    vehicle = DryRunVehicle()
    det = FakeDetector(OFF_CENTRE)
    with pytest.raises(RuntimeError):
        run(make_pipeline(det), _frames(20, fail_after=5), vehicle, rate_hz=50, display=False)
    assert vehicle.sent[-1] == VelocityCommand.zero()


def test_run_saves_video(tmp_path):
    out = tmp_path / "out.mp4"
    det = FakeDetector(CENTRED)
    run(make_pipeline(det), _frames(5), DryRunVehicle(), 50, display=False, save_path=out)
    assert out.stat().st_size > 0


def test_run_save_creates_missing_folder(tmp_path):
    out = tmp_path / "new" / "out.mp4"
    run(make_pipeline(FakeDetector(CENTRED)), _frames(3), DryRunVehicle(), 50, False, out)
    assert out.stat().st_size > 0


def test_run_save_unwritable_raises_and_stops_vehicle(tmp_path):
    blocker = tmp_path / "afile"
    blocker.write_text("x")
    vehicle = DryRunVehicle()
    with pytest.raises(OSError):
        run(
            make_pipeline(FakeDetector(CENTRED)),
            _frames(3),
            vehicle,
            50,
            False,
            blocker / "out.mp4",
        )
    assert vehicle.sent[-1] == VelocityCommand.zero()
