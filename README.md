# UAV Tracker: drone detection, tracking and lock-on

[![CI](https://github.com/latifkara/uav_object_detection/actions/workflows/ci.yml/badge.svg)](https://github.com/latifkara/uav_object_detection/actions/workflows/ci.yml)
[![License: AGPL v3](https://img.shields.io/badge/License-AGPL_v3-blue.svg)](LICENSE)
![Python](https://img.shields.io/badge/python-3.10%2B-blue)
[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/latifkara/uav_object_detection/blob/main/notebooks/train_drone_detector.ipynb)

UAV Tracker finds other drones in a UAV's camera feed and follows one of them. A YOLO11 model trained for drone detection finds the targets and ByteTrack keeps one ID per drone. The tracker applies competition-style **lock-on** rules (the target has to stay in a zone for 10 s) and steers an **ArduCopter** over MAVLink to keep the target in view.

You don't need a drone to try it. On a video file, `--vehicle dry-run` shows the commands the tracker would send instead of sending them.

## Demo

![uav-track running on a demo clip](docs/demo.gif)

*`uav-track --source assets/demo.mp4 --config configs/demo.yaml`. Orange means the lock timer is running and yellow means the target is tracked but not lockable. The bottom line shows the velocity command the tracker would send. The clip is short and filmed from a fixed camera, so [`configs/demo.yaml`](configs/demo.yaml) shortens the lock time from 10 s to 3 s; everything else uses the defaults.*

## Features

- **Drone detector:** YOLO11n trained on ~13k images from the CC BY 4.0 [Seraphim dataset](https://huggingface.co/datasets/lgrzybowski/seraphim-drone-detection-dataset). The training notebook is included and runs on Colab.
- **Multi-object tracking** with ByteTrack. One target is selected and kept by its track ID.
- **Lock-on state machine** (`SEARCHING → TRACKING → LOCKING → LOCKED`):
  - a grace period for short detection dropouts;
  - a cooldown after each lock;
  - after a lock, the tracker switches to a different drone.
- **Proportional controller.** It turns the target's pixel error into body-frame velocity and yaw-rate commands.
- **Safety rules:**
  - commands are sent only in GUIDED mode, and only while the link is alive;
  - the drone hovers when the target is lost;
  - a zero-velocity command is always sent on exit;
  - RTL on exit is optional.
- **Configuration and checks:** everything is set in one YAML file. 90+ unit tests, ruff and GitHub Actions CI.

## Architecture

```mermaid
flowchart LR
    S[Frame source<br/>video / camera / RTSP] --> D[Detector<br/>YOLO11n]
    D --> T[Tracker<br/>ByteTrack]
    T --> SEL[Target selection]
    SEL --> L[Lock-on monitor<br/>state machine]
    SEL --> C[Controller<br/>P-control]
    C --> CL[Command loop<br/>10 Hz thread]
    CL --> V{Vehicle}
    V --> M[MAVLink<br/>ArduCopter]
    V --> DR[Dry run]
    L --> H[HUD overlay<br/>display / .mp4]
    C --> H
```

Everything runs in one process. The frame loop only updates the latest velocity command. A background thread sends that command to the vehicle at a fixed rate, so a slow frame never starves the autopilot.

| Module | Responsibility |
|---|---|
| `sources.py` | Video file, camera or stream, with a timestamp per frame (video time for files) |
| `detector.py` | `Detector` protocol and the Ultralytics `YoloDetector` |
| `tracker.py` | ByteTrack adapter that gives detections persistent IDs |
| `selection.py` | Keep the current target or pick the best new one |
| `lock_on.py` | Lock-on rules: zone, size, duration, grace, cooldown |
| `controller.py` | Pixel error → body-frame `vx`, `vz`, `yaw_rate` |
| `vehicle/` | `MavlinkVehicle` (pymavlink), `DryRunVehicle`, rate-limited `CommandLoop` |
| `overlay.py` | HUD: zone, tracks, target, lock progress, FPS, command |
| `pipeline.py`, `cli.py` | Frame loop and the `uav-track` command |
| `config.py` | Typed, validated YAML configuration |

## Lock-on rules

| Rule | Default | Config key |
|---|---|---|
| The whole box must be inside the lock zone (horizontal) | 25%–75% of the width | `lock_on.zone_x` |
| The whole box must be inside the lock zone (vertical) | 5%–90% of the height | `lock_on.zone_y` |
| Box width **or** height must exceed | 5% of the frame | `lock_on.min_size` |
| Continuous time needed to lock | 10 s | `lock_on.duration_s` |
| Dropouts that do not reset the timer | ≤ 0.5 s | `lock_on.grace_s` |
| A locked target cannot be locked again for | 10 s | `lock_on.cooldown_s` |

If another drone is visible after a lock, the tracker switches to it. If there is none, it keeps following the locked drone, which can be locked again once the cooldown ends.

## Quick start

```bash
git clone https://github.com/latifkara/uav_object_detection.git
cd uav_object_detection
python -m venv .venv && source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -e ".[yolo]"

# Run the demo clip, without a drone (dry run is the default vehicle)
uav-track --source assets/demo.mp4 --config configs/demo.yaml

# Your own video, saved to a file instead of shown in a window
uav-track --source path/to/video.mp4 --save out.mp4 --no-display
```

The trained weights ([`drone_yolo11n.pt`](https://github.com/latifkara/uav_object_detection/releases/tag/v1.0.0), 5.5 MB) are downloaded from the GitHub release on first run and cached in `~/.cache/uav_tracker`. To use another file, pass `--weights path/to/model.pt`.

Keys: **ESC** or **q** to quit. `uav-track --help` lists all options.

## Running with ArduPilot SITL

1. Start a simulated copter. Use either:
   - ArduPilot's simulator: `sim_vehicle.py -v ArduCopter --console --map`; or
   - Mission Planner → *Simulation* → *Multirotor*.
2. Run the tracker against it:

```bash
uav-track --source 0 --vehicle udp:127.0.0.1:14550 --takeoff 8 --rtl
```

- `--takeoff 8` switches to GUIDED, arms, and climbs to 8 m.
- `--rtl` returns the copter home when you quit.
- If the takeoff fails or you press Ctrl+C after arming, the copter returns home (with `--rtl`) or lands. It is never left hovering without a controller.

The vehicle only receives commands while it is in **GUIDED** mode with a live heartbeat. Switching to another mode from the ground station stops the commands immediately, which gives you a manual override.

> SITL simulates the vehicle, not the camera: the video still comes from `--source`.

## Configuration

All tunables are in [`configs/default.yaml`](configs/default.yaml), each with a comment. Pass your own file with `--config my.yaml`. Missing keys fall back to the defaults, and unknown keys are rejected.

## Results

The detector was evaluated on the dataset's held-out **test split (8,349 images)**. Training used one of the four train image archives: 13,134 train and 2,000 validation images, 60 epochs, 640 px, on a free Colab T4.

| Model | mAP@0.5 | mAP@0.5:0.95 | Precision | Recall | Size |
|---|---|---|---|---|---|
| YOLO11n (drone) | **0.944** | **0.638** | 0.951 | 0.911 | 5.5 MB |

Speed: about 4 ms per image on a T4 GPU. On a laptop CPU the whole pipeline (detection, tracking and HUD) runs at about 8–10 FPS.

| Training curves | Test-set predictions |
|---|---|
| ![training curves](docs/results/results.png) | ![sample predictions](docs/results/samples.jpg) |

The curves were still rising at epoch 60, so training on more of the four train archives or for more epochs should improve the scores further. Change `TRAIN_IMAGE_BATCHES` and `EPOCHS` in the notebook to try it. The raw numbers are in [`docs/results/metrics.json`](docs/results/metrics.json). The confusion matrix is [here](docs/results/confusion_matrix.png).

## Training the detector

[`notebooks/train_drone_detector.ipynb`](notebooks/train_drone_detector.ipynb) downloads the dataset, trains YOLO11n, evaluates it on the held-out test split and packages the weights and plots.

- **Colab in the browser:** use the badge at the top, then *Runtime → Change runtime type → T4 GPU* and *Run all*.
- **VS Code:** install the *Google Colab* extension, open the notebook, *Select Kernel → Colab → GPU*, then *Run All*.

  If the kernel cannot download files, save the notebook and extract the artifacts locally:

  ```bash
  python scripts/extract_notebook_artifacts.py notebooks/train_drone_detector.ipynb artifacts/
  ```

## Project structure

```
├─ src/uav_tracker/        # the package
├─ configs/                # default.yaml (all tunables), demo.yaml
├─ assets/demo.mp4         # 18 s demo clip (CC BY 3.0, see Credits)
├─ docs/                   # demo GIF, training results
├─ notebooks/              # training notebook (Colab)
├─ scripts/                # helper scripts
├─ tests/                  # pytest suite (no GPU, camera or network needed)
└─ .github/workflows/      # CI: ruff + pytest on Python 3.10 and 3.12
```

## Development

```bash
pip install -e ".[dev]"
pytest
ruff check . && ruff format --check .
```

## Credits

- **Training data:** [Seraphim Drone Detection Dataset](https://huggingface.co/datasets/lgrzybowski/seraphim-drone-detection-dataset), CC BY 4.0.
- **Demo clip:** [`assets/demo.mp4`](assets/demo.mp4) and [`docs/demo.gif`](docs/demo.gif) are trimmed from [Quadcopter (drone)](https://commons.wikimedia.org/wiki/File:Quadcopter_(drone).webm) by Sounds of Changes / Työväenmuseo Werstas (recorded by Mikael Maffei), [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/), via Wikimedia Commons. The clip was cut to 18 s and resized; the GIF adds the tracker's HUD.

## License

[AGPL-3.0](LICENSE). The project uses Ultralytics YOLO, which is AGPL-3.0 licensed. Third-party data and media keep their own licenses (see Credits).
