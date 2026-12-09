import pytest

from uav_tracker import weights
from uav_tracker.weights import WeightsNotFoundError, ensure_weights


@pytest.fixture
def cache(tmp_path, monkeypatch):
    monkeypatch.setattr(weights, "cache_dir", lambda: tmp_path / "cache")
    return tmp_path / "cache"


def test_existing_path_returned(tmp_path):
    w = tmp_path / "w.pt"
    w.write_bytes(b"x")
    assert ensure_weights(str(w)) == w


def test_missing_explicit_path_raises(tmp_path):
    with pytest.raises(WeightsNotFoundError, match="--weights"):
        ensure_weights(str(tmp_path / "nope.pt"))


def test_none_downloads_to_cache(cache):
    calls = []

    def fake_download(url, dest):
        calls.append(url)
        dest.write_bytes(b"weights")

    path = ensure_weights(None, url="https://example.invalid/m.pt", download=fake_download)
    assert path == cache / "m.pt"
    assert path.read_bytes() == b"weights"
    # second call uses the cache
    assert ensure_weights(None, url="https://example.invalid/m.pt", download=fake_download) == path
    assert len(calls) == 1


def test_download_failure_raises_and_cleans_partial(cache):
    def failing_download(url, dest):
        dest.write_bytes(b"part")
        raise OSError("network down")

    with pytest.raises(WeightsNotFoundError, match="--weights"):
        ensure_weights(None, url="https://example.invalid/m.pt", download=failing_download)
    assert not cache.exists() or not any(cache.iterdir())


def test_cache_dir_respects_xdg(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    assert weights.cache_dir() == tmp_path / "uav_tracker"
