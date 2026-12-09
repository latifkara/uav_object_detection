"""Typed configuration loaded from YAML, with dotted-key overrides."""

from __future__ import annotations

import dataclasses
import types
import typing
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml


class ConfigError(ValueError):
    """Raised when a configuration file or override is invalid."""


def _positive(section: str, **values: float) -> None:
    for name, value in values.items():
        if value <= 0:
            raise ConfigError(f"{section}.{name} must be > 0, got {value}")


def _fraction_range(section: str, name: str, lo_hi: tuple[float, float]) -> None:
    lo, hi = lo_hi
    if not 0.0 <= lo < hi <= 1.0:
        raise ConfigError(f"{section}.{name} must satisfy 0 <= lo < hi <= 1, got {lo_hi}")


@dataclass(frozen=True)
class DetectorConfig:
    weights: str | None = None
    confidence: float = 0.35
    iou: float = 0.5
    imgsz: int = 640
    device: str | None = None

    def __post_init__(self) -> None:
        _positive("detector", confidence=self.confidence, iou=self.iou, imgsz=self.imgsz)


@dataclass(frozen=True)
class TrackerConfig:
    frame_rate: int = 30
    lost_track_buffer: int = 30
    activation_threshold: float = 0.5

    def __post_init__(self) -> None:
        _positive(
            "tracker",
            frame_rate=self.frame_rate,
            lost_track_buffer=self.lost_track_buffer,
            activation_threshold=self.activation_threshold,
        )


@dataclass(frozen=True)
class LockOnConfig:
    zone_x: tuple[float, float] = (0.25, 0.75)
    zone_y: tuple[float, float] = (0.05, 0.90)
    min_size: float = 0.05
    duration_s: float = 10.0
    grace_s: float = 0.5
    cooldown_s: float = 10.0
    locked_display_s: float = 1.0

    def __post_init__(self) -> None:
        _fraction_range("lock_on", "zone_x", self.zone_x)
        _fraction_range("lock_on", "zone_y", self.zone_y)
        _positive(
            "lock_on",
            min_size=self.min_size,
            duration_s=self.duration_s,
            cooldown_s=self.cooldown_s,
            locked_display_s=self.locked_display_s,
        )
        if self.grace_s < 0:
            raise ConfigError(f"lock_on.grace_s must be >= 0, got {self.grace_s}")


@dataclass(frozen=True)
class ControllerConfig:
    yaw_gain: float = 1.0
    max_yaw_rate: float = 0.8
    vz_gain: float = 1.0
    max_vz: float = 1.0
    forward_gain: float = 2.0
    max_forward: float = 3.0
    target_size: float = 0.15
    deadband: float = 0.05

    def __post_init__(self) -> None:
        _positive("controller", **dataclasses.asdict(self))


@dataclass(frozen=True)
class VehicleConfig:
    command_rate_hz: float = 10.0
    lost_target_timeout_s: float = 1.0

    def __post_init__(self) -> None:
        _positive("vehicle", **dataclasses.asdict(self))


@dataclass(frozen=True)
class AppConfig:
    detector: DetectorConfig = field(default_factory=DetectorConfig)
    tracker: TrackerConfig = field(default_factory=TrackerConfig)
    lock_on: LockOnConfig = field(default_factory=LockOnConfig)
    controller: ControllerConfig = field(default_factory=ControllerConfig)
    vehicle: VehicleConfig = field(default_factory=VehicleConfig)


def _coerce(section: str, name: str, value: Any, annotation: Any) -> Any:
    """Convert a raw YAML value to the dataclass field's type."""
    key = f"{section}.{name}"
    args = typing.get_args(annotation)
    is_optional = isinstance(annotation, types.UnionType) and type(None) in args
    if value is None:
        if is_optional:
            return None
        raise ConfigError(f"{key} must not be null")
    if is_optional:
        annotation = next(a for a in args if a is not type(None))
    try:
        if typing.get_origin(annotation) is tuple:
            items = tuple(float(v) for v in value)
            if len(items) != 2:
                raise ConfigError(f"{key} must have exactly 2 values, got {value!r}")
            return items
        if annotation is float:
            return float(value)
        if annotation is int:
            if float(value) != int(value):
                raise ConfigError(f"{key} must be an integer, got {value!r}")
            return int(value)
        if annotation is str:
            return str(value)
    except (TypeError, ValueError) as exc:
        if isinstance(exc, ConfigError):
            raise
        raise ConfigError(f"{key}: invalid value {value!r}") from exc
    return value


def _build(raw: dict[str, dict[str, Any]]) -> AppConfig:
    hints = typing.get_type_hints(AppConfig)
    sections: dict[str, Any] = {}
    for section, values in raw.items():
        if section not in hints:
            raise ConfigError(f"Unknown config section: {section}")
        cls = hints[section]
        field_hints = typing.get_type_hints(cls)
        kwargs = {}
        for name, value in (values or {}).items():
            if name not in field_hints:
                raise ConfigError(f"Unknown config key: {section}.{name}")
            kwargs[name] = _coerce(section, name, value, field_hints[name])
        sections[section] = cls(**kwargs)
    return AppConfig(**sections)


def load_config(path: Path | None = None, overrides: dict[str, Any] | None = None) -> AppConfig:
    """Load a config file (or the defaults when ``path`` is None) and apply dotted overrides.

    Example: ``load_config(Path("configs/default.yaml"), {"detector.weights": "best.pt"})``.
    """
    raw: dict[str, dict[str, Any]] = {}
    if path is not None:
        try:
            loaded = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        except (OSError, yaml.YAMLError) as exc:
            raise ConfigError(f"Cannot read config {path}: {exc}") from exc
        if not isinstance(loaded, dict):
            raise ConfigError(f"Config {path} must be a mapping of sections")
        raw = {k: dict(v or {}) for k, v in loaded.items()}
    for dotted, value in (overrides or {}).items():
        section, _, name = dotted.partition(".")
        if not name:
            raise ConfigError(f"Override key must look like 'section.key', got {dotted!r}")
        raw.setdefault(section, {})[name] = value
    return _build(raw)
