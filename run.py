#!/usr/bin/env python3
"""AutoSort — run the whole machine.

    python run.py --sim          the full cycle with no hardware attached
    python run.py --sim --fast   the same, without the real-time delays
    python run.py                the real machine
    python run.py -n 20          stop after 20 pieces

Every parameter lives in config.yaml.
"""
from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from autosort.config import Config
from autosort.cycle import Machine, run

log = logging.getLogger("autosort")


def build_machine(cfg: Config, simulated: bool, fast: bool) -> Machine:
    if simulated:
        from autosort.hardware.sim import build

        _world, parts = build(cfg, pieces=cfg.run.target_pieces, fast=fast)
        return Machine(cfg, **parts)

    cfg.check_hardware()

    from autosort.hardware.arm import Arm
    from autosort.hardware.bus import Bus
    from autosort.hardware.mechanisms import Bucket, Ramp, Tray, make_shaker
    from autosort.vision.camera import Camera
    from autosort.vision.classify import Classifier

    bus = Bus(cfg.bus.port)
    camera = Camera(cfg.camera)
    return Machine(
        cfg,
        bus=bus,
        bucket=Bucket(cfg.bucket, bus),
        tray=Tray(cfg.tray, make_shaker(cfg.tray, bus)),
        arm=Arm(cfg.arm),
        ramp=Ramp(cfg.ramp, bus),
        camera=camera,
        classifier=Classifier(cfg.classifier, camera, cfg.camera.px_per_mm,
                              cfg.camera.diff_threshold, cfg.catalog_path()),
    )


def main() -> None:
    ap = argparse.ArgumentParser(description="AutoSort — sort loose VEX hardware")
    ap.add_argument("--sim", action="store_true", help="run with no hardware")
    ap.add_argument("--fast", action="store_true", help="with --sim, skip the real-time waits")
    ap.add_argument("-n", "--pieces", type=int, help="stop after this many pieces")
    ap.add_argument("-c", "--config", help="path to config.yaml")
    ap.add_argument("--no-overlap", action="store_true",
                    help="finish each piece before picking the next (slower, easier to watch)")
    args = ap.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s  %(name)-18s  %(message)s",
        datefmt="%H:%M:%S",
    )

    cfg = Config.load(args.config)
    if args.pieces:
        cfg.run.target_pieces = args.pieces
    if args.no_overlap:
        cfg.run.overlap = False

    machine = build_machine(cfg, simulated=args.sim, fast=args.fast)
    machine.start()
    try:
        report = run(machine)
    finally:
        machine.stop()

    print()
    print(report)


if __name__ == "__main__":
    main()
