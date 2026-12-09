"""Multi-object tracking (ByteTrack) that gives detections persistent IDs."""

from __future__ import annotations

import numpy as np
import supervision as sv
from trackers import ByteTrackTracker as _ByteTrack

from uav_tracker.config import TrackerConfig
from uav_tracker.types import Detection, Track


class ByteTrackTracker:
    """Thin adapter around Roboflow's ByteTrack. Unconfirmed tracks (no ID yet) are dropped."""

    def __init__(self, config: TrackerConfig) -> None:
        self._tracker = _ByteTrack(
            frame_rate=config.frame_rate,
            lost_track_buffer=config.lost_track_buffer,
            track_activation_threshold=config.activation_threshold,
            high_conf_det_threshold=config.activation_threshold,
            minimum_consecutive_frames=1,
        )

    def update(self, detections: list[Detection]) -> list[Track]:
        if detections:
            dets = sv.Detections(
                xyxy=np.array([d.xyxy for d in detections], dtype=float),
                confidence=np.array([d.confidence for d in detections], dtype=float),
                class_id=np.array([d.class_id for d in detections], dtype=int),
            )
        else:
            dets = sv.Detections.empty()
        tracked = self._tracker.update(dets)
        if tracked.tracker_id is None:
            return []
        return [
            Track(int(tid), tuple(float(v) for v in xyxy), float(conf))
            for xyxy, conf, tid in zip(
                tracked.xyxy, tracked.confidence, tracked.tracker_id, strict=True
            )
            if tid >= 0
        ]
