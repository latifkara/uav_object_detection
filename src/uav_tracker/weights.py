"""Resolve the detector weights: an explicit path, or the release weights cached locally."""

from __future__ import annotations

import logging
import os
import urllib.request
from collections.abc import Callable
from pathlib import Path

log = logging.getLogger(__name__)

RELEASE_URL = "https://github.com/latifkara/uav_object_detection/releases"
DEFAULT_WEIGHTS_URL = f"{RELEASE_URL}/download/v1.0.0/drone_yolo11n.pt"


class WeightsNotFoundError(FileNotFoundError):
    """Raised when no usable weights file can be found or downloaded."""


def _message(detail: str) -> str:
    return (
        f"Model weights not found ({detail}). Pass --weights PATH or download them from "
        f"{RELEASE_URL}."
    )


def cache_dir() -> Path:
    base = os.environ.get("XDG_CACHE_HOME")
    return (Path(base) if base else Path.home() / ".cache") / "uav_tracker"


def _urlretrieve(url: str, dest: Path) -> None:
    urllib.request.urlretrieve(url, dest)  # noqa: S310 - fixed https release URL


def ensure_weights(
    path: str | None,
    url: str = DEFAULT_WEIGHTS_URL,
    download: Callable[[str, Path], None] = _urlretrieve,
) -> Path:
    """Return a local weights file.

    An explicit ``path`` must exist. ``None`` means the release weights: they are downloaded
    once into :func:`cache_dir` and reused afterwards.
    """
    if path is not None:
        p = Path(path)
        if not p.is_file():
            raise WeightsNotFoundError(_message(f"no file at {p}"))
        return p

    target = cache_dir() / url.rsplit("/", 1)[-1]
    if target.is_file():
        return target
    target.parent.mkdir(parents=True, exist_ok=True)
    partial = target.with_name(target.name + ".part")
    log.info("Downloading model weights from %s", url)
    try:
        download(url, partial)
        partial.replace(target)
    except Exception as exc:
        partial.unlink(missing_ok=True)
        raise WeightsNotFoundError(_message(f"download failed: {exc}")) from exc
    return target
