#!/usr/bin/env python3
"""Map tray pixels to the arm's own millimetres.

`find_grasp` returns a point in the tray image. The arm needs that point in its
own frame, measured from its base. A 3x3 homography does the conversion, and this
is how it gets measured.

It uses the same 3x3 grid of marks that scripts/calibrate_ik.py teaches the arm
(around tray.center_mm, 50 mm apart), so the camera and the arm are calibrated
against the very same points. Click all nine in the order printed. Nine points
for a fit that needs four means the residuals are real: a mis-click or a
mis-measured mark shows up as one point far off the rest.

    python scripts/calibrate_homography.py
    python scripts/calibrate_homography.py --spacing 50     # match calibrate_ik.py

It prints the matrix to paste into config.yaml under camera.homography.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import argparse

import cv2
import numpy as np

from autosort.config import Config
from autosort.vision.camera import crop

# Leave as None to use the calibrate_ik.py marks. Or list four or more (x, y) mm
# points in the arm's frame, in click order, to use markers of your own.
TRAY_POINTS = None


def grid_marks(cfg: Config, spacing: float) -> list[tuple[float, float]]:
    """The calibrate_ik.py marks, in its order: near row first, left to right."""
    cx, cy = cfg.tray.center_mm
    return [(cx + dx, cy + dy) for dx in (-spacing, 0, spacing) for dy in (spacing, 0, -spacing)]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--index", type=int, help="camera index (default: camera.index)")
    ap.add_argument("-c", "--config")
    ap.add_argument("--spacing", type=float, default=50.0, help="mm between marks")
    args = ap.parse_args()

    cfg = Config.load(args.config)
    points = TRAY_POINTS or grid_marks(cfg, args.spacing)
    from autosort.vision.camera import Camera

    cap = cv2.VideoCapture(args.index if args.index is not None else Camera(cfg.camera).source())
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.camera.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.camera.height)
    ok, frame = cap.read()
    cap.release()
    if not ok:
        raise SystemExit("camera read failed")

    # Click on the same crop find_grasp sees, or the pixels will not line up.
    view = crop(frame, cfg.camera.tray_roi).copy()
    clicks: list[tuple[int, int]] = []

    def on_click(event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < len(points):
            clicks.append((x, y))
            cv2.circle(view, (x, y), 6, (0, 0, 255), -1)
            cv2.putText(view, str(len(clicks)), (x + 8, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

    print("click the markers in this order, Esc to cancel:")
    for i, point in enumerate(points, 1):
        print(f"  {i}. {point} mm")
    cv2.namedWindow("tray")
    cv2.setMouseCallback("tray", on_click)
    while len(clicks) < len(points):
        cv2.imshow("tray", view)
        if cv2.waitKey(20) == 27:
            raise SystemExit("cancelled")
    cv2.destroyAllWindows()

    if len(points) < 4:
        raise SystemExit("need at least four points")
    # Least squares over every point, so the residuals below mean something.
    h, _ = cv2.findHomography(np.array(clicks, dtype=np.float64),
                              np.array(points, dtype=np.float64), 0)

    print(f"\nresidual on the {len(points)} points:")
    worst = 0.0
    for (px, py), (mx, my) in zip(clicks, points):
        v = h @ np.array([px, py, 1.0])
        gx, gy = v[0] / v[2], v[1] / v[2]
        err = float(np.hypot(gx - mx, gy - my))
        worst = max(worst, err)
        print(f"  ({mx:7.1f}, {my:7.1f}) -> ({gx:7.1f}, {gy:7.1f})   {err:5.2f} mm")
    print(f"worst {worst:.2f} mm — re-click or remeasure if this is over a millimetre or two")

    print("\npaste into config.yaml under camera:\n")
    rows = ", ".join("[%.8g, %.8g, %.8g]" % tuple(row) for row in h)
    print(f"  homography: [{rows}]")
    print("  homography_calibrated: true")


if __name__ == "__main__":
    main()
