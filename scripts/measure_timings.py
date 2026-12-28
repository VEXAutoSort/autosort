#!/usr/bin/env python3
"""Time the real mechanisms, so the cycle budget is measured instead of assumed.

None of this needs the homography or the catalog. The bucket, tray and ramp are
servos on the bus, and the arm's poses are joint angles straight out of
config.yaml, so every number here can be taken before any camera calibration.

    python scripts/measure_timings.py                 # mechanisms only
    python scripts/measure_timings.py --with-arm      # also time the arm's moves

It prints the values to paste into config.yaml, and what they imply for the
cycle. Nothing is written automatically — read the numbers first.

The arm moves to its taught poses with an EMPTY gripper. Clear the tray and the
ramp before running with --with-arm.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import argparse
import statistics
import time

from autosort.config import Config


def timed(label: str, fn, repeats: int = 3) -> float:
    """Run fn a few times, report the median. Servos vary run to run."""
    runs = []
    for i in range(repeats):
        start = time.monotonic()
        fn()
        runs.append(time.monotonic() - start)
        print(f"  {label:22s} {runs[-1]:6.2f}s" + ("" if i else "   (1st)"))
    median = statistics.median(runs)
    spread = max(runs) - min(runs)
    print(f"  {label:22s} {median:6.2f}s  median, spread {spread:.2f}\n")
    return median


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--with-arm", action="store_true",
                    help="also time the arm's pose moves (gripper empty, stage clear)")
    ap.add_argument("-c", "--config")
    ap.add_argument("--repeats", type=int, default=3)
    args = ap.parse_args()

    cfg = Config.load(args.config)

    from autosort.hardware.bus import Bus
    from autosort.hardware.mechanisms import Bucket, Ramp, Tray, make_shaker

    bus = Bus(cfg.bus.port)
    bus.open()
    bucket, tray, ramp = Bucket(cfg.bucket, bus), Tray(cfg.tray, make_shaker(cfg.tray, bus)), Ramp(cfg.ramp, bus)

    results = {}
    try:
        print(f"\nmechanism bus on {cfg.bus.port}, {args.repeats} repeats each\n")
        bucket.home(); tray.home(); ramp.home()
        time.sleep(1.0)

        print("bucket")
        results["bucket.open_s"] = timed("tip and close", bucket.release_dose, args.repeats)

        print("tray")
        results["tray dose shake"] = timed("dose pulses", tray.vibrate, args.repeats)
        results["tray nudge"] = timed("nudge pulse", tray.nudge, args.repeats)

        print("ramp")
        labels = [l for l in cfg.ramp.bins if l != "unknown"]
        rotations = []
        for label in labels:
            start = time.monotonic()
            ramp.rotate_to(label)
            rotations.append(time.monotonic() - start)
            print(f"  rotate -> {label:12s} {rotations[-1]:6.2f}s")
        print()
        results["ramp.release"] = timed("lower, dwell, raise", ramp.release, args.repeats)

        # deg_per_s from the longest sweep, which is the one that matters
        far = max(cfg.ramp.bins.values()) - min(cfg.ramp.bins.values())
        ramp.rotate_to(labels[0])
        start = time.monotonic()
        ramp.rotate_to(max(cfg.ramp.bins, key=lambda k: cfg.ramp.bins[k]))
        sweep = time.monotonic() - start
        if sweep > 0.05:
            results["ramp.deg_per_s"] = far / sweep
            print(f"  full sweep {far:.0f} deg in {sweep:.2f}s "
                  f"-> {far / sweep:.0f} deg/s\n")

        if args.with_arm:
            from autosort.hardware.arm import Arm

            print("arm — pose moves, gripper empty")
            arm = Arm(cfg.arm)
            arm.connect()
            try:
                arm.home()
                time.sleep(1.0)
                results["arm.timing.move_s"] = timed(
                    "home -> tray_hover", lambda: arm.move_to("tray_hover"), args.repeats)
                timed("tray -> ramp_place", lambda: arm.move_to("ramp_place"), args.repeats)
                results["arm.timing.grip_s"] = timed(
                    "open gripper", arm._open_gripper, args.repeats)
                arm.home()
            finally:
                arm.disconnect()
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        tray.stop()
        bus.close()

    print("=" * 62)
    print("measured — paste into config.yaml:\n")
    for key, value in results.items():
        print(f"  {key:24s} {value:.2f}")

    move = results.get("arm.timing.move_s")
    grip = results.get("arm.timing.grip_s")
    if move and grip:
        pick = 2 * grip + 3 * move
        place = grip + 2 * move
        per_piece = pick + place + cfg.tray.settle_s
        print(f"\n  arm.timing.pick_s        {pick:.2f}   (2 grip + 3 moves)")
        print(f"  arm.timing.place_s       {place:.2f}   (1 grip + 2 moves)")
        print(f"\ncycle: {per_piece:.1f}s a piece before dosing overhead"
              f"  ->  about {3600 / per_piece:.0f} pieces an hour")
        print("That rate is measured timings, not a sorted run. Run `run.py -n 200`")
        print("for the real one.")
    else:
        print("\nRe-run with --with-arm for the arm's moves and the cycle estimate.")


if __name__ == "__main__":
    main()
