"""``uav-track`` command-line entry point."""

from __future__ import annotations

import argparse
import logging
from pathlib import Path

from uav_tracker import __version__
from uav_tracker.config import ConfigError, load_config
from uav_tracker.controller import Controller
from uav_tracker.lock_on import LockOnMonitor
from uav_tracker.pipeline import Pipeline, run
from uav_tracker.sources import SourceError, open_source
from uav_tracker.tracker import ByteTrackTracker
from uav_tracker.weights import WeightsNotFoundError, ensure_weights

log = logging.getLogger("uav_tracker")
DEFAULT_CONFIG = Path("configs/default.yaml")
EXIT_USAGE = 2
EXIT_INTERRUPTED = 130


def _abort_flight(vehicle, rtl: bool) -> None:
    """After a failed takeoff, never leave an armed copter hovering without a controller."""
    if not getattr(vehicle, "armed", False):
        return
    if rtl:
        vehicle.return_to_launch()
    else:
        log.warning("Vehicle is armed: switching to LAND")
        vehicle.land()


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="uav-track",
        description="Detect, track and lock on to drones; optionally steer an ArduCopter.",
    )
    p.add_argument("--source", required=True, help="video file, camera index (0) or stream URL")
    p.add_argument(
        "--config", type=Path, help=f"YAML config (default: {DEFAULT_CONFIG} if present)"
    )
    p.add_argument("--weights", help="YOLO weights file (default: download release weights)")
    p.add_argument(
        "--vehicle",
        default="dry-run",
        help='"dry-run" (default) or a MAVLink address, e.g. udp:127.0.0.1:14550',
    )
    p.add_argument("--save", type=Path, help="write the annotated video to this .mp4 file")
    p.add_argument("--no-display", action="store_true", help="do not open a preview window")
    p.add_argument("--takeoff", type=float, metavar="METERS", help="arm and take off first")
    p.add_argument("--rtl", action="store_true", help="switch the vehicle to RTL on exit")
    p.add_argument("--log-level", default="INFO", choices=["DEBUG", "INFO", "WARNING", "ERROR"])
    p.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    return p


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    logging.basicConfig(
        level=args.log_level, format="%(asctime)s %(levelname)-7s %(name)s: %(message)s"
    )

    config_path = args.config or (DEFAULT_CONFIG if DEFAULT_CONFIG.is_file() else None)
    overrides = {"detector.weights": args.weights} if args.weights else {}
    vehicle = None
    try:
        cfg = load_config(config_path, overrides)
        frames = open_source(args.source)
        weights = ensure_weights(cfg.detector.weights)
        from uav_tracker.detector import YoloDetector
        from uav_tracker.vehicle import create_vehicle

        detector = YoloDetector(cfg.detector, weights)
        vehicle = create_vehicle(args.vehicle)
    except (
        ConfigError,
        SourceError,
        WeightsNotFoundError,
        ImportError,
        ConnectionError,
        TimeoutError,
    ) as exc:
        log.error("%s", exc)
        if vehicle is not None:
            vehicle.close()
        return EXIT_USAGE

    if args.takeoff:
        if not hasattr(vehicle, "arm_and_takeoff"):
            log.warning("--takeoff ignored for the dry-run vehicle")
        else:
            try:
                vehicle.arm_and_takeoff(args.takeoff)
            except (TimeoutError, KeyboardInterrupt) as exc:
                interrupted = isinstance(exc, KeyboardInterrupt)
                log.error("Takeoff aborted: %s", "interrupted" if interrupted else exc)
                _abort_flight(vehicle, args.rtl)
                vehicle.close()
                return EXIT_INTERRUPTED if interrupted else EXIT_USAGE

    pipeline = Pipeline(
        detector,
        ByteTrackTracker(cfg.tracker),
        LockOnMonitor(cfg.lock_on),
        Controller(cfg.controller),
        cfg,
    )
    try:
        locks = run(
            pipeline,
            frames,
            vehicle,
            cfg.vehicle.command_rate_hz,
            display=not args.no_display,
            save_path=args.save,
        )
    finally:
        if args.rtl:
            vehicle.return_to_launch()
        vehicle.close()
    log.info("Done: %d lock(s)", locks)
    if args.save:
        log.info("Annotated video written to %s", args.save)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
