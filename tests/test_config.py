from pathlib import Path

import pytest

from uav_tracker.config import ConfigError, load_config

ROOT = Path(__file__).resolve().parents[1]


def _yaml(tmp_path, text):
    path = tmp_path / "cfg.yaml"
    path.write_text(text, encoding="utf-8")
    return path


def test_defaults_match_yaml():
    assert load_config(ROOT / "configs" / "default.yaml") == load_config(None)


def test_override_dotted_key():
    cfg = load_config(None, {"lock_on.duration_s": 5})
    assert cfg.lock_on.duration_s == 5.0
    assert isinstance(cfg.lock_on.duration_s, float)


def test_yaml_lists_become_tuples(tmp_path):
    cfg = load_config(_yaml(tmp_path, "lock_on:\n  zone_x: [0.2, 0.8]\n"))
    assert cfg.lock_on.zone_x == (0.2, 0.8)


def test_unknown_key_rejected(tmp_path):
    with pytest.raises(ConfigError, match="lock_on.bogus"):
        load_config(_yaml(tmp_path, "lock_on:\n  bogus: 1\n"))


def test_unknown_section_rejected():
    with pytest.raises(ConfigError, match="nope"):
        load_config(None, {"nope.x": 1})


def test_invalid_zone_rejected(tmp_path):
    with pytest.raises(ConfigError):
        load_config(_yaml(tmp_path, "lock_on:\n  zone_x: [0.8, 0.2]\n"))


@pytest.mark.parametrize(
    "key, value",
    [
        ("lock_on.min_size", 0),
        ("lock_on.duration_s", -1),
        ("vehicle.command_rate_hz", 0),
        ("lock_on.grace_s", -0.1),
    ],
)
def test_invalid_values_rejected(key, value):
    with pytest.raises(ConfigError):
        load_config(None, {key: value})


def test_zero_grace_allowed():
    assert load_config(None, {"lock_on.grace_s": 0}).lock_on.grace_s == 0.0


def test_weights_override_and_nullable():
    assert load_config(None).detector.weights is None
    assert load_config(None, {"detector.weights": "x.pt"}).detector.weights == "x.pt"


def test_demo_config_only_shortens_lock():
    demo = load_config(ROOT / "configs" / "demo.yaml")
    assert demo.lock_on.duration_s == 3.0
    assert demo.controller == load_config(None).controller
