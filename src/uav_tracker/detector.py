"""Drone detector interface and the Ultralytics YOLO implementation."""

from __future__ import annotations

from pathlib import Path
from typing import Protocol

import numpy as np

from uav_tracker.config import DetectorConfig
from uav_tracker.types import Detection

DRONE_CLASS_ID = 0


class Detector(Protocol):
    def detect(self, frame: np.ndarray) -> list[Detection]: ...


class YoloDetector:
    """Runs a YOLO model trained on a single ``drone`` class (see notebooks/)."""

    def __init__(self, config: DetectorConfig, weights_path: Path) -> None:
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise ImportError('Install the YOLO extra: pip install -e ".[yolo]"') from exc
        self._cfg = config
        self._model = YOLO(str(weights_path))

    def detect(self, frame: np.ndarray) -> list[Detection]:
        cfg = self._cfg
        result = self._model.predict(
            frame,
            conf=cfg.confidence,
            iou=cfg.iou,
            imgsz=cfg.imgsz,
            device=cfg.device,
            verbose=False,
        )[0]
        boxes = result.boxes
        return [
            Detection(tuple(float(v) for v in xyxy), float(conf), int(cls))
            for xyxy, conf, cls in zip(
                boxes.xyxy.cpu().numpy(),
                boxes.conf.cpu().numpy(),
                boxes.cls.cpu().numpy(),
                strict=True,
            )
            if int(cls) == DRONE_CLASS_ID
        ]
