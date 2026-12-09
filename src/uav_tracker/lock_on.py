"""Lock-on state machine: a target must stay in the lock zone, large enough, for a set time."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from uav_tracker.config import LockOnConfig
from uav_tracker.geometry import inside_zone, size_fraction
from uav_tracker.types import Box, FrameSize, Track

_EPS = 1e-9


class LockState(Enum):
    SEARCHING = "searching"  # no target
    TRACKING = "tracking"  # target present, lock conditions not met (or in cooldown)
    LOCKING = "locking"  # lock timer running
    LOCKED = "locked"  # a lock just completed (shown for locked_display_s)


@dataclass(frozen=True)
class LockStatus:
    state: LockState
    target_id: int | None
    progress: float  # 0..1 of the lock duration
    lock_count: int
    just_locked: bool  # True only on the update where a lock completes


class LockOnMonitor:
    """Tracks lock-on progress for the selected target.

    Rules (all values from :class:`LockOnConfig`):

    * The condition holds when the whole box is inside the lock zone, its width or height
      exceeds ``min_size`` of the frame, and the target is not in cooldown.
    * Detection dropouts (no target) up to ``grace_s`` keep the timer; longer ones reset it.
      A visible target that fails the condition, or a different target ID, resets it at once.
    * After ``duration_s`` of the condition the target is locked, counted, and excluded from
      new locks for ``cooldown_s``.
    """

    def __init__(self, config: LockOnConfig) -> None:
        self._cfg = config
        self._lock_count = 0
        self._target_id: int | None = None
        self._start_t: float | None = None
        self._last_ok_t: float | None = None
        self._last_box: Box | None = None
        self._cooldowns: dict[int, float] = {}
        self._last_lock_t: float | None = None
        self._locked_id: int | None = None

    @property
    def lock_count(self) -> int:
        return self._lock_count

    @property
    def last_box(self) -> Box | None:
        """Last box that satisfied the lock condition (used during short dropouts)."""
        return self._last_box

    def excluded_ids(self, t: float) -> set[int]:
        return {tid for tid, until in self._cooldowns.items() if until > t}

    def _condition(self, target: Track, frame: FrameSize, excluded: set[int]) -> bool:
        cfg = self._cfg
        w_frac, h_frac = size_fraction(target.xyxy, frame)
        return (
            target.track_id not in excluded
            and inside_zone(target.xyxy, frame, cfg.zone_x, cfg.zone_y)
            and (w_frac > cfg.min_size or h_frac > cfg.min_size)
        )

    def _reset_timer(self) -> None:
        self._start_t = None
        self._last_ok_t = None
        self._last_box = None

    def update(self, t: float, target: Track | None, frame: FrameSize) -> LockStatus:
        cfg = self._cfg
        self._cooldowns = {tid: until for tid, until in self._cooldowns.items() if until > t}
        excluded = set(self._cooldowns)

        if target is not None and target.track_id != self._target_id:
            self._target_id = target.track_id
            self._reset_timer()

        # A gap longer than the grace period breaks the timer, even if the target is back now.
        if self._last_ok_t is not None and t - self._last_ok_t > cfg.grace_s + _EPS:
            self._reset_timer()

        if target is not None:
            if self._condition(target, frame, excluded):
                if self._start_t is None:
                    self._start_t = t
                self._last_ok_t = t
                self._last_box = target.xyxy
            else:
                # The target is visible but out of the zone / too small: reset at once.
                self._reset_timer()

        just_locked = False
        if self._start_t is not None and t - self._start_t >= cfg.duration_s - _EPS:
            just_locked = True
            self._lock_count += 1
            self._cooldowns[self._target_id] = t + cfg.cooldown_s
            self._last_lock_t = t
            self._locked_id = self._target_id
            self._reset_timer()

        locked_shown = (
            self._last_lock_t is not None and t - self._last_lock_t < cfg.locked_display_s - _EPS
        )
        if locked_shown:
            state, target_id, progress = LockState.LOCKED, self._locked_id, 1.0
        elif self._start_t is not None:
            progress = min(1.0, (t - self._start_t) / cfg.duration_s)
            state, target_id = LockState.LOCKING, self._target_id
        elif target is not None:
            state, target_id, progress = LockState.TRACKING, target.track_id, 0.0
        else:
            state, target_id, progress = LockState.SEARCHING, None, 0.0

        return LockStatus(state, target_id, progress, self._lock_count, just_locked)
