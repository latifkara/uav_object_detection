# UAV Tracker Redesign Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the two legacy scripts with a tested, installable Python package (`uav_tracker`) that detects drones with a custom-trained YOLO model, tracks one target, applies Teknofest-style lock-on rules and steers an ArduCopter over MAVLink (or a dry-run vehicle).

**Architecture:** Single process, frame loop: `FrameSource → Detector → Tracker → select_target → LockOnMonitor → Controller → CommandLoop(Vehicle)`, with an `Overlay` HUD. Vehicle commands are sent by a background thread at a fixed rate; the frame loop only updates the latest command. Everything except the YOLO detector is testable without weights, camera, GPU or network.

**Tech Stack:** Python ≥3.10, OpenCV, NumPy, PyYAML, supervision (ByteTrack), pymavlink, Ultralytics YOLO (optional extra `[yolo]`), pytest, ruff, GitHub Actions.

**Spec:** `docs/superpowers/specs/2026-12-08-uav-tracker-redesign-design.md` (Turkish). Read it before starting.

## Global Constraints

- Python ≥ 3.10; CI on Ubuntu with Python 3.10 and 3.12.
- No `dronekit`. Vehicle link via `pymavlink` only.
- Licence: AGPL-3.0 (`LICENSE` file, `license = "AGPL-3.0-or-later"` in `pyproject.toml`).
- All code, comments, docstrings, log messages, CLI help and README in English.
- No magic numbers or hard-coded paths in code: every tunable lives in `configs/default.yaml` and the config dataclasses.
- No large binaries in git: no `.pt`/`.weights`/datasets. Add them to `.gitignore`.
- Use `logging`, never `print` (except the notebook).
- Tests must not need model weights, a camera, a GPU, network or SITL. `ultralytics` is imported lazily, only inside `YoloDetector`.
- Coordinates: pixel `xyxy` boxes everywhere (`x1, y1, x2, y2`, floats).
- MAVLink body frame (NED): `vx` forward +, `vy` right +, `vz` **down** +, `yaw_rate` clockwise + (rad/s).
- Only ArduCopter is supported.
- Work on branch `redesign`. Commit after every task.

## Review Focus

1. **Video ends or camera unplugged mid-run.** Expect a clean exit: the loop stops, a zero-velocity command is sent, windows and writers close, exit code 0. Pinned in Task 10.
2. **The pilot switches the mode away from GUIDED, or the MAVLink link drops.** Expect no more velocity commands, a warning log and no crash. Pinned in Task 7.
3. **Weights missing because the release is not published yet.** Expect a one-line, actionable error ("download weights or pass --weights") and exit code 2, not a traceback. Pinned in Task 8 and Task 10.
4. **Non-640×480 input (1920×1080, portrait).** Expect zones, errors and size thresholds to scale with the real frame size. Pinned in Task 5 and Task 6.
5. **ByteTrack gives the target a new ID after an occlusion.** Expect the lock timer to restart for the new ID; time must not carry over. Pinned in Task 5.

---

## File Structure

```
uav_object_detection/
├─ src/uav_tracker/
│  ├─ __init__.py          # __version__
│  ├─ config.py            # dataclasses + load_config()
│  ├─ types.py             # Detection, Track, VelocityCommand, FrameSize
│  ├─ geometry.py          # box helpers
│  ├─ selection.py         # select_target()
│  ├─ lock_on.py           # LockState, LockStatus, LockOnMonitor
│  ├─ controller.py        # Controller
│  ├─ vehicle/
│  │  ├─ __init__.py       # Vehicle protocol, create_vehicle()
│  │  ├─ dry_run.py        # DryRunVehicle
│  │  ├─ mavlink.py        # MavlinkVehicle
│  │  └─ command_loop.py   # CommandLoop (rate-limited sender thread)
│  ├─ detector.py          # Detector protocol, YoloDetector
│  ├─ weights.py           # ensure_weights(), WeightsNotFoundError
│  ├─ tracker.py           # ByteTrackTracker
│  ├─ overlay.py           # draw_hud()
│  ├─ sources.py           # open_source() -> iterator of (frame, t)
│  ├─ pipeline.py          # Pipeline, FrameResult, run()
│  └─ cli.py               # main()
├─ configs/default.yaml
├─ notebooks/train_drone_detector.ipynb
├─ scripts/extract_notebook_artifacts.py
├─ tests/ (one test file per module)
├─ docs/ (architecture, results images, demo GIF)
├─ .github/workflows/ci.yml
├─ pyproject.toml, README.md, LICENSE, .gitignore
```

---

### Task 1: Training notebook (the long pole, first)

**Files:**
- Create: `notebooks/train_drone_detector.ipynb`
- Create: `scripts/extract_notebook_artifacts.py`
- Test: `tests/test_extract_notebook_artifacts.py`

**Interfaces:**
- Produces: the notebook artifact `drone_yolo11n.pt` (trained weights), `results/` (PR curve, confusion matrix, sample predictions, `metrics.json` with `map50`, `map50_95`, `precision`, `recall`); `extract(notebook_path: Path, out_dir: Path) -> list[Path]`.

The owner runs this notebook in VS Code with the Colab extension (kernel = Colab GPU). The builder cannot run it.

- [ ] **Step 1: Create branch** `git checkout -b redesign`.
- [ ] **Step 2: Pick the dataset.** Use a public drone/UAV detection dataset in YOLO format whose licence allows redistributing derived weights (CC BY 4.0, MIT or similar; not NC). It must download without interactive login. If a Roboflow key is unavoidable, read it from Colab secrets or env var `ROBOFLOW_API_KEY`, never hard-coded. Record the dataset name, URL and licence in the notebook's first markdown cell.
- [ ] **Step 3: Write the notebook cells, in this order:**
  1. Markdown: purpose, dataset + licence, "Runtime → GPU", expected runtime.
  2. `!pip install ultralytics` plus a GPU check (`torch.cuda.is_available()`, assert with a clear message).
  3. Dataset download and `data.yaml` path. One class: `drone`.
  4. Train: `YOLO("yolo11n.pt").train(data=..., epochs=100, imgsz=640, batch=-1, patience=20, project="runs", name="drone")`. Keep epochs and imgsz as variables at the top.
  5. Validate, then write `results/metrics.json` and copy `PR_curve.png`, `confusion_matrix.png`, `results.png` and 6 val prediction images into `results/`.
  6. Copy `best.pt` to `drone_yolo11n.pt`. Zip `drone_yolo11n.pt` + `results/` into `artifacts.zip`.
  7. Download cell: try `google.colab.files.download("artifacts.zip")`. Also print `ARTIFACT_ZIP_BASE64:` followed by the base64 of the zip on one line. This is the fallback, in case the VS Code extension cannot download files.
- [ ] **Step 4: Write the failing test** `test_extract_decodes_and_strips`. Build a minimal notebook JSON in `tmp_path` with one cell output whose text is `"ARTIFACT_ZIP_BASE64:" + base64(zip containing "a.txt" = b"hi")` and one normal output `"mAP50: 0.9"`. Call `extract(nb, out)`. Assert `(out / "a.txt").read_bytes() == b"hi"`. Assert that the notebook re-read from disk no longer contains `ARTIFACT_ZIP_BASE64` and still contains `mAP50: 0.9`.
- [ ] **Step 5: Run** `pytest tests/test_extract_notebook_artifacts.py -v` and confirm it fails with ImportError/ModuleNotFoundError. (Create `tests/conftest.py` that adds `scripts/` to `sys.path` for this test.)
- [ ] **Step 6: Implement** `extract(notebook_path: Path, out_dir: Path) -> list[Path]` in `scripts/extract_notebook_artifacts.py`, plus an argparse `__main__` (`python scripts/extract_notebook_artifacts.py NOTEBOOK OUT_DIR`). Use only the stdlib (`json`, `base64`, `zipfile`). Remove only the outputs carrying the payload line and write the notebook back.
- [ ] **Step 7: Run the test** and confirm it passes.
- [ ] **Step 8: Validate the notebook JSON:** `python -c "import json;json.load(open('notebooks/train_drone_detector.ipynb'))"` gives no error.
- [ ] **Step 9: Commit** `feat: add Colab training notebook and artifact extractor`.
- [ ] **Step 10: Hand-off to owner.** Tell the owner to open the notebook in VS Code, select the Colab GPU kernel, Run All, then save the notebook. Continue with Task 2 meanwhile. Task 12 resumes when the run is done.

---

### Task 2: Project scaffold, cleanup, CI

**Files:**
- Create: `pyproject.toml`, `src/uav_tracker/__init__.py`, `tests/test_package.py`, `.github/workflows/ci.yml`, `LICENSE`, `.gitignore`
- Delete: `tracker_yeni.py`, `drone_kontrol_yeni.py`, `pay1.pkl`, `models/` (`git rm`)

**Interfaces:**
- Produces: importable `uav_tracker` with `__version__ = "1.0.0"`; console script `uav-track = "uav_tracker.cli:main"`.

- [ ] **Step 1: Write the failing test** `test_version`: `import uav_tracker; assert uav_tracker.__version__ == "1.0.0"`.
- [ ] **Step 2: Run** `pytest tests/test_package.py -v` and confirm it fails with ModuleNotFoundError.
- [ ] **Step 3: Write `pyproject.toml`** using the hatchling build backend and a src layout.
  - Dependencies: `numpy>=1.24`, `opencv-python>=4.8`, `pyyaml>=6`, `supervision>=0.25`, `pymavlink>=2.4.41`.
  - Extras: `yolo = ["ultralytics>=8.3"]`, `dev = ["pytest>=8", "ruff>=0.6"]`.
  - `requires-python = ">=3.10"`.
  - Ruff: line-length 100, rules `E,F,I,UP,B`.
- [ ] **Step 4: Create** `src/uav_tracker/__init__.py` with `__version__`.
- [ ] **Step 5: Supporting files.**
  - `LICENSE` holds the full AGPL-3.0 text.
  - `.gitignore` covers Python defaults plus `*.pt`, `*.weights`, `*.onnx`, `runs/`, `datasets/`, `artifacts.zip`, `*.mp4` except `assets/*.mp4`.
  - `git rm` the legacy files and `models/`.
- [ ] **Step 6: Install and test.** Run `pip install -e ".[dev]"` and `pytest -v`; expect PASS. Run `ruff check . && ruff format --check .`; expect clean.
- [ ] **Step 7: Write the CI workflow** `.github/workflows/ci.yml`.
  - Triggers: push and pull_request.
  - Runner: ubuntu-latest, with a matrix over Python 3.10 and 3.12.
  - Steps: checkout, setup-python, `pip install -e ".[dev]"`, `ruff check .`, `ruff format --check .`, `pytest -q`.
- [ ] **Step 8: Commit** `chore: scaffold uav_tracker package, CI and AGPL licence; remove legacy scripts`.

---

### Task 3: Config

**Files:**
- Create: `src/uav_tracker/config.py`, `configs/default.yaml`
- Test: `tests/test_config.py`

**Interfaces:**
- Produces (all `@dataclass(frozen=True)`):
  - `DetectorConfig(weights: str | None = None, confidence: float = 0.35, iou: float = 0.5, imgsz: int = 640, device: str | None = None)`
  - `TrackerConfig(frame_rate: int = 30, lost_track_buffer: int = 30)`
  - `LockOnConfig(zone_x: tuple[float, float] = (0.25, 0.75), zone_y: tuple[float, float] = (0.05, 0.90), min_size: float = 0.05, duration_s: float = 10.0, grace_s: float = 0.5, cooldown_s: float = 10.0, locked_display_s: float = 1.0)`
  - `ControllerConfig(yaw_gain: float = 1.0, max_yaw_rate: float = 0.8, vz_gain: float = 1.0, max_vz: float = 1.0, forward_gain: float = 2.0, max_forward: float = 3.0, target_size: float = 0.15, deadband: float = 0.05)`
  - `VehicleConfig(command_rate_hz: float = 10.0, lost_target_timeout_s: float = 1.0)`
  - `AppConfig(detector, tracker, lock_on, controller, vehicle)` holding one of each.
  - `load_config(path: Path | None = None, overrides: dict[str, Any] | None = None) -> AppConfig`. `None` means the dataclass defaults. Overrides use dotted keys, e.g. `{"detector.weights": "x.pt"}`.
  - `ConfigError(ValueError)`.

`configs/default.yaml` mirrors every default above, with a one-line comment per key explaining it.

- [ ] **Step 1: Write the failing tests:**
  - `test_defaults_match_yaml`: `load_config(Path("configs/default.yaml")) == load_config(None)`.
  - `test_override_dotted_key`: `load_config(None, {"lock_on.duration_s": 5}).lock_on.duration_s == 5.0`.
  - `test_unknown_key_rejected`: YAML containing `lock_on: {bogus: 1}` raises `ConfigError` whose message contains `"lock_on.bogus"`.
  - `test_invalid_zone_rejected`: `zone_x: [0.8, 0.2]` raises `ConfigError`.
  - `test_invalid_values_rejected`: `min_size: 0`, `duration_s: -1` and `command_rate_hz: 0` each raise `ConfigError`.
- [ ] **Step 2: Run** `pytest tests/test_config.py -v` and confirm it fails.
- [ ] **Step 3: Implement.** Parse YAML with `yaml.safe_load`. Convert lists to tuples. Validate in `__post_init__`: zones must satisfy 0 ≤ lo < hi ≤ 1, and every duration, gain, rate and size must be > 0, except `grace_s`, which must be ≥ 0.
- [ ] **Step 4: Run the tests** and confirm they pass.
- [ ] **Step 5: Commit** `feat: add typed YAML config`.

---

### Task 4: Core types, geometry, target selection

**Files:**
- Create: `src/uav_tracker/types.py`, `src/uav_tracker/geometry.py`, `src/uav_tracker/selection.py`
- Test: `tests/test_geometry.py`, `tests/test_selection.py`

**Interfaces:**
- Produces:
  - `FrameSize(width: int, height: int)` (frozen dataclass)
  - `Detection(xyxy: tuple[float, float, float, float], confidence: float, class_id: int = 0)`
  - `Track(track_id: int, xyxy: tuple[float, float, float, float], confidence: float)`
  - `VelocityCommand(vx: float = 0.0, vy: float = 0.0, vz: float = 0.0, yaw_rate: float = 0.0)` with classmethod `zero()`
  - `geometry.center(xyxy) -> tuple[float, float]`
  - `geometry.size_fraction(xyxy, frame: FrameSize) -> tuple[float, float]`, returning (w/width, h/height)
  - `geometry.inside_zone(xyxy, frame, zone_x, zone_y) -> bool`. True only when the **whole** box is inside the zone.
  - `geometry.normalized_offset(xyxy, frame) -> tuple[float, float]`. Offset of the box centre from the frame centre, in [-1, 1]; +x is right, +y is down.
  - `selection.select_target(tracks: Sequence[Track], current_id: int | None, excluded_ids: Collection[int], frame: FrameSize, min_size: float) -> Track | None`

Selection rules, in order:
1. If `current_id` is among the tracks and not excluded, keep it.
2. Otherwise pick the non-excluded track with size ≥ `min_size` (width **or** height fraction) that is closest to the frame centre.
3. Otherwise, if `current_id` is still among the tracks (even when excluded), keep following it.
4. Otherwise return `None`.

- [ ] **Step 1: Write the failing tests.** `frame = FrameSize(1920, 1080)` unless a test says otherwise.
  - `test_inside_zone_requires_whole_box`. Zone x is (0.25, 0.75), i.e. 480–1440 px. Box (500, 100, 900, 500) → True. Box (400, 100, 900, 500) → False.
  - `test_inside_zone_scales_with_portrait_frame`, with `FrameSize(720, 1280)`. Box (200, 100, 500, 400) → True. Box (100, 100, 500, 400) → False.
  - `test_normalized_offset`. A box centred at (1440, 540) → (0.5, 0.0). A box centred at (960, 1080) → (0.0, 1.0).
  - `test_size_fraction`. Box (0, 0, 192, 54) → (0.1, 0.05).
  - `test_keeps_current_target`. Current id 7 is present and a closer track exists → returns id 7.
  - `test_picks_closest_to_center_when_no_current`.
  - `test_ignores_too_small`. The only track is 10×10 px → `None`.
  - `test_switches_away_from_excluded`. Current 7 is excluded and track 9 is valid → 9.
  - `test_follows_excluded_when_no_alternative`. Current 7 is excluded and is the only track → 7.
  - `test_empty_tracks_returns_none`.
- [ ] **Step 2: Run** `pytest tests/test_geometry.py tests/test_selection.py -v` and confirm it fails.
- [ ] **Step 3: Implement** the types, geometry and `select_target` per the signatures and rules above.
- [ ] **Step 4: Run the tests** and confirm they pass.
- [ ] **Step 5: Commit** `feat: add core types, box geometry and target selection`.

---

### Task 5: Lock-on state machine

**Files:**
- Create: `src/uav_tracker/lock_on.py`
- Test: `tests/test_lock_on.py`

**Interfaces:**
- Consumes: `LockOnConfig`, `Track`, `FrameSize`, `geometry.inside_zone`, `geometry.size_fraction`.
- Produces:
  - `class LockState(Enum)`: `SEARCHING`, `TRACKING`, `LOCKING`, `LOCKED`.
  - `@dataclass(frozen=True) LockStatus(state: LockState, target_id: int | None, progress: float, lock_count: int, just_locked: bool)`. `progress` runs 0..1 over `duration_s`.
  - `class LockOnMonitor(config: LockOnConfig)`:
    - `update(t: float, target: Track | None, frame: FrameSize) -> LockStatus`
    - `excluded_ids(t: float) -> set[int]`, the IDs still inside their cooldown
    - property `lock_count`

Rules:
- The condition for a target is: `inside_zone` **and** (`w_frac > min_size` **or** `h_frac > min_size`) **and** the ID is not excluded.
- The timer starts on the first `t` where the condition holds.
- A gap of missing target or failed condition lasting ≤ `grace_s` keeps the timer. During the gap the last known box is used and the state stays `LOCKING`. A gap > `grace_s` resets the timer.
- A different `target_id` resets the timer immediately.
- When `t - start ≥ duration_s`:
  - `lock_count += 1`, the ID goes into the cooldown set until `t + cooldown_s`, `just_locked=True` on that update only, and the timer resets.
  - The state is `LOCKED` for `locked_display_s` after a lock. While `LOCKED` is shown, `target_id` is the locked ID.
- The other states:
  - `SEARCHING` when there is no target and no grace.
  - `TRACKING` when there is a target but the condition is false or the ID is excluded.
  - `LOCKING` while the timer runs.

- [ ] **Step 1: Write the failing tests.** Use `frame = FrameSize(1280, 720)`, a valid box `(500, 200, 700, 400)` (inside the zone, ≥ 5%) and an out-of-zone box `(50, 200, 250, 400)`. Feed updates every 0.1 s.
  - `test_locks_after_10s_continuous`. Track id 1 is valid from t=0 to t=10.0. Expect `just_locked` exactly at the first update with t ≥ 10.0, `lock_count == 1`, state `LOCKED`.
  - `test_no_lock_at_9_9s`. Valid until t=9.9 → `lock_count == 0` and progress ≈ 0.99.
  - `test_short_dropout_within_grace_keeps_timer`. Valid 0–5 s, `None` for 0.4 s, valid again → lock at t ≈ 10.0, not later.
  - `test_long_dropout_resets_timer`. Valid 0–5 s, `None` for 0.6 s, valid again from t=5.6 → no lock before t=15.6.
  - `test_leaving_zone_beyond_grace_resets`. Same as above, but with the out-of-zone box instead of `None`.
  - `test_id_change_resets_timer`. Id 1 valid 0–6 s, then id 2 at the same box → no lock until t ≥ 16.0. (Review Focus 5.)
  - `test_too_small_target_never_locks`. Box `(600, 300, 640, 330)` (40×30 px < 5% of 1280 and 720) → state `TRACKING` for 15 s, no lock.
  - `test_locked_id_excluded_during_cooldown`. After locking id 1 at t=10: `1 in excluded_ids(10.5)`, `1 not in excluded_ids(20.1)`. Further updates with id 1 during cooldown give state `TRACKING` (after the `locked_display_s` window) and do not count.
  - `test_relock_same_target_after_cooldown`. Keep feeding id 1 → second lock at t ≈ 30.0 (10 s cooldown, then 10 s lock).
  - `test_searching_when_no_target`. A first update with `None` gives `SEARCHING`, progress 0.
  - `test_scales_with_resolution`. Use `FrameSize(1920, 1080)` and the valid box scaled ×1.5 → locks at t ≈ 10.0. (Review Focus 4.)
- [ ] **Step 2: Run** `pytest tests/test_lock_on.py -v` and confirm it fails.
- [ ] **Step 3: Implement** `LockOnMonitor`. It holds `_start_t`, `_last_ok_t`, `_target_id`, `_cooldowns: dict[int, float]`, `_last_lock_t` and `_last_box`.
- [ ] **Step 4: Run the tests** and confirm they pass.
- [ ] **Step 5: Commit** `feat: add lock-on state machine with grace period and cooldown`.

---

### Task 6: Controller

**Files:**
- Create: `src/uav_tracker/controller.py`
- Test: `tests/test_controller.py`

**Interfaces:**
- Consumes: `ControllerConfig`, `Track`, `FrameSize`, `VelocityCommand`, `geometry.normalized_offset`, `geometry.size_fraction`.
- Produces: `class Controller(config: ControllerConfig)` with `compute(target: Track | None, frame: FrameSize) -> VelocityCommand`.

The control law (P-only). `ex, ey` = `normalized_offset`. `s` = height fraction of the box.
- `yaw_rate = clamp(yaw_gain * dz(ex), ±max_yaw_rate)`
- `vz = clamp(vz_gain * dz(ey), ±max_vz)`. The target below centre gives positive `ey`, positive `vz`, so the drone descends.
- `vx = clamp(forward_gain * dz(target_size - s), ±max_forward)`. A small target means move forward.
- `vy = 0`.
- `dz(e) = 0 if |e| < deadband else e`.
- `target is None` → `VelocityCommand.zero()`.

- [ ] **Step 1: Write the failing tests.**
  - `test_none_target_gives_zero`.
  - `test_centered_target_at_desired_size_gives_zero`. For 1280×720, a box centred at (640, 360) with height 108 px (0.15) → all components 0.
  - `test_target_right_yaws_clockwise`. Centre x = 960 → `yaw_rate > 0`, and `yaw_rate == pytest.approx(0.5)` with default gains.
  - `test_target_below_descends`. Centre y = 540 → `vz > 0`.
  - `test_small_target_moves_forward_and_big_backward`. Height 0.05 → `vx > 0`. Height 0.4 → `vx < 0`.
  - `test_outputs_are_clamped`. A box at the far edge with `yaw_gain=10` → `yaw_rate == max_yaw_rate`.
  - `test_deadband`. `ex = 0.03` → `yaw_rate == 0`.
  - `test_same_relative_box_same_command_across_resolutions`. 640×480 versus 1920×1440 with a proportional box → equal commands. (Review Focus 4.)
- [ ] **Step 2: Run** `pytest tests/test_controller.py -v` and confirm it fails.
- [ ] **Step 3: Implement** `Controller.compute`.
- [ ] **Step 4: Run the tests** and confirm they pass.
- [ ] **Step 5: Commit** `feat: add proportional body-frame controller`.

---

### Task 7: Vehicles and command loop

**Files:**
- Create: `src/uav_tracker/vehicle/__init__.py`, `dry_run.py`, `mavlink.py`, `command_loop.py`
- Test: `tests/test_vehicle.py`, `tests/test_command_loop.py`

**Interfaces:**
- Consumes: `VelocityCommand`, `VehicleConfig`.
- Produces:
  - `class Vehicle(Protocol)`: `send_velocity(cmd: VelocityCommand) -> bool` (False when the command was not sent), `return_to_launch() -> None`, `close() -> None`, property `mode: str`.
  - `DryRunVehicle()`. Keeps `sent: list[VelocityCommand]`. `mode` is always `"GUIDED"`.
  - `MavlinkVehicle(connection)` takes an injected pymavlink connection, plus `MavlinkVehicle.connect(address: str, timeout_s: float = 30.0) -> MavlinkVehicle`, which calls `mavutil.mavlink_connection(address)` and `wait_heartbeat(timeout=...)`.
    - `arm_and_takeoff(altitude_m: float, timeout_s: float = 60.0) -> None`.
    - It starts a daemon receiver thread that reads `HEARTBEAT` (updates `mode` via `mavutil.mode_string_v10`) and `GLOBAL_POSITION_INT`. It sets `link_alive = False` when no heartbeat arrives for 3 s.
  - `create_vehicle(spec: str) -> Vehicle`. `"dry-run"` gives `DryRunVehicle`; anything else goes to `MavlinkVehicle.connect(spec)`.
  - `CommandLoop(vehicle: Vehicle, rate_hz: float)`: `start()`, `set(cmd: VelocityCommand)`, `stop(send_zero: bool = True)`. It is a daemon thread that sends the latest command every `1/rate_hz` s and survives exceptions from `send_velocity` by logging them.

MAVLink details for `send_velocity`:
- Message: `set_position_target_local_ned_send(0, target_system, target_component, MAV_FRAME_BODY_OFFSET_NED, type_mask, 0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate)`.
- `type_mask = 0b0000_0101_1100_0111` (1479): ignore position, acceleration and yaw; use velocity and yaw_rate.
- It sends only when `mode == "GUIDED"` and `link_alive`. Otherwise it returns False and logs a warning once per change.

`return_to_launch` sets mode `RTL`. `arm_and_takeoff` does the following:
1. Set GUIDED.
2. Arm with `arducopter_arm()`, then `motors_armed_wait()` with a timeout.
3. `MAV_CMD_NAV_TAKEOFF` with param7 = altitude.
4. Wait until `relative_alt / 1000 >= 0.95 * altitude`.
5. Raise `TimeoutError` on timeout.

- [ ] **Step 1: Write the failing tests.** Use a `FakeConnection` exposing `target_system`, `target_component`, `mav` (records `set_position_target_local_ned_send` args), `set_mode(...)` and `recv_match(...)`. Feed `mode` and `link_alive` directly in the tests.
  - `test_dry_run_records_commands`.
  - `test_mavlink_sends_body_velocity_with_yaw_rate`. Check the frame `MAV_FRAME_BODY_OFFSET_NED`, `type_mask == 1479`, velocity args `(1.0, 0.0, -0.5)` and yaw_rate `0.2`.
  - `test_mavlink_drops_commands_when_not_guided`. With mode `"LOITER"` → returns False and records nothing. (Review Focus 2.)
  - `test_mavlink_drops_commands_when_link_lost`. With `link_alive=False` → returns False. (Review Focus 2.)
  - `test_create_vehicle_dry_run`.
  - `test_command_loop_sends_latest_at_rate`. `rate_hz=50`, `set(cmd_a)`, then `set(cmd_b)`, `time.sleep(0.1)`, `stop()`. The last sent is `zero()`, and `cmd_b` appears in `sent`.
  - `test_command_loop_survives_vehicle_exception`. A vehicle whose `send_velocity` raises once → the loop keeps sending.
- [ ] **Step 2: Run** `pytest tests/test_vehicle.py tests/test_command_loop.py -v` and confirm it fails.
- [ ] **Step 3: Implement** the vehicles and the loop.
- [ ] **Step 4: Run the tests** and confirm they pass.
- [ ] **Step 5: Commit** `feat: add MAVLink and dry-run vehicles with rate-limited command loop`.

---

### Task 8: Detector, weights, tracker

**Files:**
- Create: `src/uav_tracker/detector.py`, `src/uav_tracker/weights.py`, `src/uav_tracker/tracker.py`
- Test: `tests/test_weights.py`, `tests/test_tracker.py`

**Interfaces:**
- Consumes: `DetectorConfig`, `TrackerConfig`, `Detection`, `Track`.
- Produces:
  - `class Detector(Protocol)`: `detect(frame: np.ndarray) -> list[Detection]`.
  - `YoloDetector(config: DetectorConfig, weights_path: Path)`. It imports `ultralytics` inside `__init__`. If that fails it raises `ImportError('Install the YOLO extra: pip install -e ".[yolo]"')`. It calls `model.predict(frame, conf=, iou=, imgsz=, device=, verbose=False)` and keeps only class 0.
  - `weights.DEFAULT_WEIGHTS_URL = "https://github.com/latifkara/uav_object_detection/releases/download/v1.0.0/drone_yolo11n.pt"`.
  - `weights.cache_dir() -> Path`, which is `~/.cache/uav_tracker` (respects `XDG_CACHE_HOME`).
  - `weights.ensure_weights(path: str | None, url: str = DEFAULT_WEIGHTS_URL, download: Callable[[str, Path], None] = _urlretrieve) -> Path`.
    - An existing path is returned as-is.
    - `None` gives the cached file, downloading it first if it is missing.
    - A missing explicit path, or a download error, raises `WeightsNotFoundError` with this message: `"Model weights not found. Pass --weights PATH or download them from <release url>."`
    - A partial download is deleted.
  - `ByteTrackTracker(config: TrackerConfig)`: `update(detections: list[Detection]) -> list[Track]`. It wraps `supervision.ByteTrack(frame_rate=..., lost_track_buffer=...)` via `sv.Detections(xyxy=np.array, confidence=np.array, class_id=np.array)` and `update_with_detections`.

- [ ] **Step 1: Write the failing tests.**
  - `test_existing_path_returned`.
  - `test_missing_explicit_path_raises`. The message contains `--weights`. (Review Focus 3.)
  - `test_none_downloads_to_cache`. Uses a fake `download` that writes bytes and monkeypatches `cache_dir` to `tmp_path`.
  - `test_download_failure_raises_and_cleans_partial`. The fake writes a partial file, then raises `OSError` → `WeightsNotFoundError` and no file left behind. (Review Focus 3.)
  - `test_tracker_keeps_id_across_frames`. The same box shifted by 5 px over 5 frames gives the same `track_id` each frame.
  - `test_tracker_empty_input`. `update([])` → `[]`.
- [ ] **Step 2: Run** `pytest tests/test_weights.py tests/test_tracker.py -v` and confirm it fails.
- [ ] **Step 3: Implement** the three modules. (`YoloDetector` has no unit test; it is checked manually in Task 12.)
- [ ] **Step 4: Run the tests** and confirm they pass.
- [ ] **Step 5: Commit** `feat: add YOLO detector, weights resolver and ByteTrack wrapper`.

---

### Task 9: Overlay HUD

**Files:**
- Create: `src/uav_tracker/overlay.py`
- Test: `tests/test_overlay.py`

**Interfaces:**
- Consumes: `Track`, `LockStatus`, `LockState`, `VelocityCommand`, `FrameSize`, `LockOnConfig`.
- Produces: `draw_hud(frame: np.ndarray, tracks: Sequence[Track], target: Track | None, status: LockStatus, command: VelocityCommand, lock_cfg: LockOnConfig, fps: float) -> np.ndarray`. It draws in place and returns the same array.

What the HUD draws:
- The lock zone rectangle.
- All tracks: thin grey box plus `#id conf`.
- The target box, coloured by state: TRACKING yellow, LOCKING orange, LOCKED red.
- A progress bar under the target while LOCKING.
- A top-left text block: state, `Locks: N`, `FPS`.
- A bottom-left command readout: `vx vy vz yaw`.
- An arrow from the frame centre to the target centre.
- Line widths and fonts scale with frame height (`max(1, h // 360)`).

- [ ] **Step 1: Write the failing tests.**
  - `test_draw_hud_returns_same_array_and_modifies_pixels`. A black 720×1280 frame with one target in the LOCKING state → `out is frame` and `frame.any()`.
  - `test_draw_hud_handles_no_target`. With `SEARCHING` and `target=None` → no exception.
- [ ] **Step 2: Run** `pytest tests/test_overlay.py -v` and confirm it fails.
- [ ] **Step 3: Implement** `draw_hud`.
- [ ] **Step 4: Run the tests** and confirm they pass.
- [ ] **Step 5: Commit** `feat: add HUD overlay`.

---

### Task 10: Frame sources, pipeline, CLI

**Files:**
- Create: `src/uav_tracker/sources.py`, `src/uav_tracker/pipeline.py`, `src/uav_tracker/cli.py`
- Test: `tests/test_sources.py`, `tests/test_pipeline.py`, `tests/test_cli.py`

**Interfaces:**
- Consumes: everything above.
- Produces:
  - `sources.open_source(source: str) -> Iterator[tuple[np.ndarray, float]]`.
    - A digit string opens a camera index; anything else is a file path or URL.
    - Timestamp `t`: files use `CAP_PROP_POS_MSEC / 1000`; cameras and streams use `time.monotonic()`.
    - The iterator ends cleanly when `read()` fails.
    - Raises `SourceError` if the source cannot be opened.
  - `@dataclass FrameResult(tracks: list[Track], target: Track | None, status: LockStatus, command: VelocityCommand)`.
  - `Pipeline(detector: Detector, tracker, monitor: LockOnMonitor, controller: Controller, config: AppConfig)` with `process(frame: np.ndarray, t: float) -> FrameResult`.
    - It chains detect → track → `select_target(tracks, current_id, monitor.excluded_ids(t), frame_size, lock_on.min_size)` → `monitor.update` → `controller.compute`.
    - The command becomes `zero()` when the target has been missing for longer than `vehicle.lost_target_timeout_s`.
    - During that timeout the last command is held, decayed to zero.
  - `run(pipeline: Pipeline, frames: Iterable[tuple[np.ndarray, float]], vehicle: Vehicle, rate_hz: float, display: bool, save_path: Path | None) -> int`. It returns the lock count.
    - It owns the `CommandLoop`.
    - It stops on ESC or `q` (when displaying), on the end of frames, or on `KeyboardInterrupt`.
    - It always runs `loop.stop(send_zero=True)`, releases the writer and destroys windows in a `finally` block.
  - `cli.main(argv: list[str] | None = None) -> int` with these flags:
    - `--source` (required)
    - `--config` (default `configs/default.yaml` if present, else defaults)
    - `--weights`
    - `--vehicle` (default `dry-run`)
    - `--save`
    - `--no-display`
    - `--takeoff METERS`
    - `--rtl` (RTL on exit)
    - `--log-level` (default INFO)

    `WeightsNotFoundError` and `SourceError` produce one error log line and exit code 2. A normal exit returns 0.

- [ ] **Step 1: Write the failing tests.**
  - `test_open_source_file_yields_frames_with_video_time`. Write a 10-frame 25 fps mp4 to `tmp_path` with `cv2.VideoWriter` → 10 frames, with `t` increasing by ≈ 0.04.
  - `test_open_source_missing_file_raises`.
  - `test_pipeline_locks_with_fake_detector`. The `FakeDetector` returns a valid box every frame. Run 11 s of frames at 10 fps through `process` → the final `lock_count == 1`.
  - `test_pipeline_zero_command_after_lost_timeout`. The detector returns boxes for 1 s, then nothing for 1.5 s → the command is `zero()` at the end.
  - `test_run_sends_zero_on_end_of_frames`. Use `DryRunVehicle`, 20 synthetic frames and `display=False` → it returns, and `vehicle.sent[-1] == VelocityCommand.zero()`. (Review Focus 1.)
  - `test_run_sends_zero_when_source_raises_midway`. A frame generator that raises `RuntimeError` after 5 frames → the exception propagates, and `vehicle.sent[-1]` is zero. (Review Focus 1.)
  - `test_cli_missing_weights_exits_2`. `main(["--source", str(video), "--weights", "nope.pt", "--no-display"])` returns 2. (Review Focus 3.)
  - `test_cli_help`. `main(["--help"])` raises `SystemExit(0)`.
- [ ] **Step 2: Run** `pytest tests/test_sources.py tests/test_pipeline.py tests/test_cli.py -v` and confirm it fails.
- [ ] **Step 3: Implement** the sources, the pipeline and the CLI. FPS is an exponential moving average of the frame time.
- [ ] **Step 4: Run** `pytest -v` and `ruff check . && ruff format --check .`. Expect everything to pass and be clean.
- [ ] **Step 5: Commit** `feat: add frame sources, pipeline and uav-track CLI`.

---

### Task 11: README (pre-results)

**Files:**
- Modify: `README.md` (full rewrite, English)

- [ ] **Step 1: Write README sections in this order.**
  1. Title, one-line pitch, and badges (CI, licence, Python).
  2. A demo placeholder **section heading only**, with the comment `<!-- demo GIF added after training -->`.
  3. Features.
  4. Architecture: a Mermaid flowchart of the pipeline in the spec, plus a table of modules.
  5. Lock-on rules: a table of the config values and their meaning.
  6. Quick start: `pip install -e ".[yolo]"`, then `uav-track --source path/to/video.mp4`, the dry-run explanation, and `--save`.
  7. Running with ArduPilot SITL:
     - Start SITL with `sim_vehicle.py -v ArduCopter --console --map`, or use Mission Planner's simulator.
     - Run `uav-track --source 0 --vehicle udp:127.0.0.1:14550 --takeoff 8 --rtl`.
     - Add the safety notes: GUIDED-only, zero velocity on exit.
  8. Configuration: link `configs/default.yaml`.
  9. Training: the notebook plus an "Open in Colab" badge and VS Code Colab extension instructions. Results come in Task 12.
  10. Project structure, development (`pip install -e ".[dev]"`, `pytest`, `ruff`) and licence (AGPL-3.0, Ultralytics note).
- [ ] **Step 2: Verify that every command in the README parses:** `uav-track --help` exits 0. Check that the Mermaid block renders by previewing it in VS Code's markdown preview.
- [ ] **Step 3: Commit** `docs: rewrite README for the new package`.

---

### Task 12: Results, release, demo (after the owner's Colab run)

**Blocked on:** the owner having run the notebook in Task 1 and saved it.

**Files:**
- Modify: `notebooks/train_drone_detector.ipynb` (payload stripped), `README.md`
- Create: `docs/results/*` (PR curve, confusion matrix, sample predictions), `docs/demo.gif`, `assets/demo.mp4` (≤ 10 MB, licence OK)

- [ ] **Step 1: Get the artifacts.** Run `python scripts/extract_notebook_artifacts.py notebooks/train_drone_detector.ipynb artifacts/` (or use the zip the owner downloaded). Check that `artifacts/drone_yolo11n.pt` and `artifacts/results/metrics.json` exist.
- [ ] **Step 2: Manual check of `YoloDetector`.** Run `uav-track --source assets/demo.mp4 --weights artifacts/drone_yolo11n.pt --save out.mp4 --no-display`. It must exit 0, and `out.mp4` must show boxes and a lock. Pick a short demo clip with an open licence and record its source in the README.
- [ ] **Step 3: Make the GIF.** Build `docs/demo.gif` from `out.mp4` (≤ 8 MB; 10–15 s, 720 px wide, made with ffmpeg or OpenCV + imageio). Copy the result images to `docs/results/`.
- [ ] **Step 4: Fill the README.** Put the GIF into the demo section, and add a Results section with the metrics table (mAP50, mAP50-95, precision, recall from `metrics.json`) and the images.
- [ ] **Step 5: Commit** `docs: add training results and demo` (no `.pt` in the commit; check with `git status`).
- [ ] **Step 6: Get the owner's approval, then publish the release.** Run `gh release create v1.0.0 artifacts/drone_yolo11n.pt --title "v1.0.0" --notes "..."`. Then check that `ensure_weights(None)` downloads the file: delete the cache and run `uav-track --source assets/demo.mp4 --no-display`, which must exit 0.
- [ ] **Step 7: Push.** With the owner's approval, push the branch, open a PR to `master`/`main` and let CI pass.
