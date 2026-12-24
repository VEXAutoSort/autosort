#!/usr/bin/env python3
"""Teach the arm the tray: fit the IK's joint signs and offsets on the real machine.

Redo this whenever the tray, the arm or the arm's lerobot calibration changes.

Before you start, mark a 3x3 grid on the tray floor with a fine pen on masking
tape, measured from the arm's pan axis (+x straight out, +y to the left). The
script prints the nine positions. Use the SAME marks for
scripts/calibrate_homography.py, so the camera and the arm agree on where things
are even if the ruler was a millimetre off.

    python scripts/calibrate_ik.py               teach the 9 marks, fit, write config.yaml
    python scripts/calibrate_ik.py --verify      then hover over each mark to check by eye
    python scripts/calibrate_ik.py --from data/ik_teach_20261220-1530.json
                                                 refit saved points, no arm needed
    python scripts/calibrate_ik.py --poses       read home / tray_hover / ramp_place

Teaching: the joints go limp, the gripper stays shut. Hold the arm by the wrist,
put the jaw tips on each mark, keep the gripper about vertical, press ENTER.
It takes about five minutes. Every taught point is saved under data/ so the fit
can be rerun, and so you have the numbers for the write-up.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import argparse
import json
import math
import re
import time

from autosort.config import Config
from autosort.kinematics import PLANAR, ArmModel, FitResult, fit

ROOT = Path(__file__).resolve().parent.parent
JOINTS = PLANAR + ("wrist_roll",)
GOOD_RMS_MM = 2.0
REDO_POINT_MM = 5.0


def marks(cfg: Config, spacing: float) -> list[tuple[float, float, float]]:
    cx, cy = cfg.tray.center_mm
    return [(cx + dx, cy + dy, 0.0) for dx in (-spacing, 0, spacing) for dy in (spacing, 0, -spacing)]


def teach(arm, points) -> tuple[list, dict]:
    """Walk the user through every mark, then the wrist roll. Returns samples and roll."""
    arm.torque(False, list(JOINTS))
    arm.torque(True, ["gripper"])
    arm._close_gripper()

    samples = []
    print("\nJoints are free. Put the closed jaw tips on each mark, gripper about vertical.")
    print("ENTER records, s skips a mark you cannot reach.\n")
    for i, (x, y, z) in enumerate(points, 1):
        answer = input(f"  mark {i}/{len(points)} at x {x:5.0f}  y {y:+5.0f} mm: ").strip().lower()
        if answer == "s":
            continue
        joints = arm.joints()
        samples.append(({j: joints[j] for j in JOINTS}, (x, y, z)))
        print("      " + "  ".join(f"{j.split('_')[-1]} {joints[j]:7.2f}" for j in PLANAR))

    print("\nWrist roll, at the centre mark:")
    input("  turn the wrist so the jaws close toward and away from the arm's base, ENTER: ")
    radial = arm.joints()["wrist_roll"]
    input("  now turn it about 45 degrees CLOCKWISE seen from above, ENTER: ")
    turned = arm.joints()["wrist_roll"]
    delta = turned - radial
    if abs(delta) < 10:
        print(f"  the wrist only moved {delta:.1f} deg — roll left uncalibrated")
        roll = {}
    else:
        # clockwise from above is negative yaw in the arm's frame
        roll = {"sign": -1.0 if delta > 0 else 1.0, "offset": radial}
    arm.torque(True)
    return samples, roll


def report(result: FitResult, samples) -> None:
    print("\nfit, mark by mark:")
    for (servo, target), err in zip(samples, result.residuals_mm):
        flag = "   <- re-teach" if err > REDO_POINT_MM else ""
        print(f"  ({target[0]:5.0f}, {target[1]:+5.0f})  {err:5.2f} mm{flag}")
    m = result.model
    print(f"\n  rms {result.rms_mm:.2f} mm, worst {result.worst_mm:.2f} mm")
    print(f"  shoulder pivot {m.base_height:.1f} mm above the tray floor, "
          f"{m.shoulder_x:.1f} mm ahead of the pan axis")
    print(f"  tray leans {math.degrees(math.atan(m.side_tilt)):+.1f} deg side to side "
          "against the arm (corrected for)")
    print("  signs   " + ", ".join(f"{j} {m.signs[j]:+.0f}" for j in JOINTS))
    print("  offsets " + ", ".join(f"{j} {m.offsets[j]:.2f}" for j in JOINTS))


def write_config(path: Path, model: ArmModel) -> None:
    """Replace only the fitted lines under arm.ik, keeping every comment."""
    text = path.read_text()

    def sub(pattern: str, value: str) -> None:
        nonlocal text
        text, n = re.subn(pattern, lambda m: m.group(1) + value, text, count=1, flags=re.M)
        if n != 1:
            raise SystemExit(f"could not find {pattern!r} in {path}; paste the values by hand")

    sub(r"^(    base_height: *)[-+\d.]+", f"{model.base_height:.1f}")
    sub(r"^(    shoulder_x: *)[-+\d.]+", f"{model.shoulder_x:.1f}")
    sub(r"^(    side_tilt: *)[-+\d.]+", f"{model.side_tilt:.5f}")
    sub(r"^(    signs: *)\{[^}\n]*\}", "{" + ", ".join(f"{j}: {model.signs[j]:.0f}" for j in JOINTS) + "}")
    sub(r"^(    offsets: *)\{[^}\n]*\}", "{" + ", ".join(f"{j}: {model.offsets[j]:.2f}" for j in JOINTS) + "}")
    sub(r"^(    calibrated: *)\w+", "true")
    path.write_text(text)

    check = ArmModel.from_cfg(Config.load(path).arm.ik)
    assert all(abs(check.offsets[j] - model.offsets[j]) < 0.01 for j in JOINTS)
    print(f"\nwrote arm.ik into {path}")


def verify(arm, model: ArmModel, points, hover_mm: float = 15.0) -> None:
    print(f"\nHovering {hover_mm:.0f} mm over each mark. The jaw tips should sit right "
          "above it. Ctrl-C to stop.")
    for x, y, _ in points:
        above, _, pitch = model.solve_pick(x, y, hover_mm, hover_mm + 40)
        arm._send(above)
        arm._send(model.ik(x, y, hover_mm, 0.0, pitch))
        input(f"  over ({x:.0f}, {y:+.0f}) — ENTER for the next mark: ")
        arm._send(above)
    arm.home()


def read_poses(arm) -> None:
    arm.torque(False)
    print("\nJoints are free. Pose the arm, ENTER to read it.")
    for name in ("home", "tray_hover", "ramp_place"):
        input(f"  {name}: ")
        j = arm.joints()
        body = ", ".join(f"{k}: {j[k]:.0f}" for k in JOINTS + ("gripper",))
        print(f"    {name + ':':12s}{{{body}}}")
    arm.torque(True)
    print("\npaste those into config.yaml under arm.poses")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-c", "--config")
    ap.add_argument("--spacing", type=float, default=50.0,
                    help="mm between marks (default 50; the flat floor is 138 across)")
    ap.add_argument("--from", dest="from_file", help="refit points saved by an earlier run")
    ap.add_argument("--verify", action="store_true", help="after the fit, hover over each mark")
    ap.add_argument("--poses", action="store_true", help="only read the three named poses")
    ap.add_argument("--dry-run", action="store_true", help="fit and report, do not write config")
    args = ap.parse_args()

    cfg = Config.load(args.config)
    start = ArmModel.from_cfg(cfg.arm.ik)
    points = marks(cfg, args.spacing)
    arm = None

    if args.from_file:
        saved = json.loads(Path(args.from_file).read_text())
        samples = [(s["servo"], tuple(s["target"])) for s in saved["samples"]]
        roll = saved.get("roll", {})
    else:
        from autosort.hardware.arm import Arm

        print("tray marks, mm from the arm's pan axis (+x out, +y left):")
        for i, (x, y, _) in enumerate(points, 1):
            print(f"  {i}. x {x:5.0f}  y {y:+5.0f}")
        arm = Arm(cfg.arm)
        arm.connect()
        if args.poses:
            try:
                read_poses(arm)
            finally:
                arm.disconnect()
            return
        try:
            samples, roll = teach(arm, points)
        except KeyboardInterrupt:
            arm.disconnect()
            raise SystemExit("\ncancelled")
        out = ROOT / "data" / f"ik_teach_{time.strftime('%Y%m%d-%H%M')}.json"
        out.parent.mkdir(exist_ok=True)
        out.write_text(json.dumps({
            "when": time.strftime("%Y-%m-%d %H:%M"),
            "links": {k: getattr(start, k) for k in ("link_1", "link_2", "tool_len")},
            "samples": [{"servo": s, "target": list(t)} for s, t in samples],
            "roll": roll,
        }, indent=2))
        print(f"\nsaved the taught points to {out.relative_to(ROOT)}")

    if len(samples) < 5:
        raise SystemExit(f"only {len(samples)} marks taught; need at least 5 spread over the tray")

    result = fit(samples, start)
    if roll:
        result.model.signs["wrist_roll"] = roll["sign"]
        result.model.offsets["wrist_roll"] = roll["offset"]
    report(result, samples)

    if result.rms_mm > GOOD_RMS_MM:
        print(f"\nrms is over {GOOD_RMS_MM} mm. Usual causes: a mark measured wrong, the "
              "tip not on the mark when ENTER was pressed, or link lengths off by more "
              "than a few mm. Re-teach the flagged marks before trusting this.")
    if not args.dry_run:
        write_config(cfg.path, result.model)

    if args.verify and arm is not None:
        try:
            verify(arm, result.model, points)
        finally:
            arm.disconnect()
    elif arm is not None:
        arm.home()
        arm.disconnect()


if __name__ == "__main__":
    main()
