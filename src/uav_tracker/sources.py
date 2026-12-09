"""Frame sources: video files, cameras and network streams, each frame with a timestamp."""

from __future__ import annotations

import time
from collections.abc import Iterator
from pathlib import Path

import cv2
import numpy as np

DEFAULT_FPS = 30.0


class SourceError(RuntimeError):
    """Raised when a frame source cannot be opened."""


def open_source(source: str) -> Iterator[tuple[np.ndarray, float]]:
    """Open ``source`` and return an iterator of ``(frame, t)``.

    ``source`` is a camera index (``"0"``), a video file path, or a stream URL (``rtsp://...``).
    Files use video time (frame index / fps), so lock timing matches the video, not the
    processing speed. Cameras and streams use wall-clock time. Opening errors are raised here,
    not on the first ``next()``.
    """
    is_file = False
    if source.isdigit():
        cap = cv2.VideoCapture(int(source))
    elif "://" in source:
        cap = cv2.VideoCapture(source)
    else:
        if not Path(source).is_file():
            raise SourceError(f"Video file not found: {source}")
        cap = cv2.VideoCapture(source)
        is_file = True
    if not cap.isOpened():
        cap.release()
        raise SourceError(f"Cannot open video source: {source}")
    return _frames(cap, is_file)


def _frames(cap: cv2.VideoCapture, is_file: bool) -> Iterator[tuple[np.ndarray, float]]:
    fps = cap.get(cv2.CAP_PROP_FPS) or DEFAULT_FPS
    index = 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                return
            yield frame, (index / fps if is_file else time.monotonic())
            index += 1
    finally:
        cap.release()
