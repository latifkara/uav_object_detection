import importlib.util
from pathlib import Path

import pytest

from uav_tracker.config import DetectorConfig
from uav_tracker.detector import YoloDetector


@pytest.mark.skipif(
    importlib.util.find_spec("ultralytics") is not None, reason="ultralytics is installed"
)
def test_missing_ultralytics_gives_install_hint():
    with pytest.raises(ImportError, match=r"\.\[yolo\]"):
        YoloDetector(DetectorConfig(), Path("w.pt"))
