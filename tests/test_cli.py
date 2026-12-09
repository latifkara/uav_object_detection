import pytest

from tests.helpers import write_video
from uav_tracker.cli import main


def test_cli_missing_weights_exits_2(tmp_path, caplog):
    video = write_video(tmp_path / "v.mp4")
    code = main(["--source", str(video), "--weights", str(tmp_path / "nope.pt"), "--no-display"])
    assert code == 2
    assert "--weights" in caplog.text


def test_cli_missing_source_exits_2(tmp_path):
    assert main(["--source", str(tmp_path / "missing.mp4"), "--no-display"]) == 2


def test_cli_help():
    with pytest.raises(SystemExit) as exc:
        main(["--help"])
    assert exc.value.code == 0


class AbortingVehicle:
    """Arms, then fails during the climb."""

    def __init__(self, error):
        self.error, self.modes, self.closed, self.armed = error, [], False, False

    mode = "GUIDED"

    def arm_and_takeoff(self, altitude_m):
        self.armed = True
        raise self.error

    def return_to_launch(self):
        self.modes.append("RTL")

    def land(self):
        self.modes.append("LAND")

    def send_velocity(self, cmd):
        return True

    def close(self):
        self.closed = True


@pytest.fixture
def aborting(monkeypatch, tmp_path):
    import uav_tracker.cli as cli
    import uav_tracker.detector as detector
    import uav_tracker.vehicle as vehicle_mod

    holder = {}

    def make(error):
        v = AbortingVehicle(error)
        holder["v"] = v
        monkeypatch.setattr(cli, "ensure_weights", lambda path: tmp_path / "w.pt")
        monkeypatch.setattr(detector, "YoloDetector", lambda cfg, w: object())
        monkeypatch.setattr(vehicle_mod, "create_vehicle", lambda spec: v)
        return v

    video = write_video(tmp_path / "v.mp4")
    base = ["--source", str(video), "--vehicle", "udp:x", "--takeoff", "8", "--no-display"]
    return make, base


def test_takeoff_timeout_after_arming_returns_home_with_rtl(aborting):
    make, base = aborting
    v = make(TimeoutError("climb too slow"))
    assert main([*base, "--rtl"]) == 2
    assert v.modes == ["RTL"]
    assert v.closed


def test_takeoff_timeout_after_arming_lands_without_rtl(aborting):
    make, base = aborting
    v = make(TimeoutError("climb too slow"))
    assert main(base) == 2
    assert v.modes == ["LAND"]
    assert v.closed


def test_ctrl_c_during_takeoff_lands(aborting):
    make, base = aborting
    v = make(KeyboardInterrupt())
    assert main(base) == 130
    assert v.modes == ["LAND"]
    assert v.closed
