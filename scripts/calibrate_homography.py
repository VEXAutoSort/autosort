#!/usr/bin/env python3
"""Map tray pixels to the arm's own millimetres.

`find_grasp` returns a point in the tray image. The arm needs that point in its
own frame, measured from its base. A 3x3 homography does the conversion, and this
is how it gets measured.

Put four markers on the tray, far apart, in a rectangle. Measure each one from the
arm's base with a ruler: +x straight out in front, +y to the left. Put those four
pairs in TRAY_POINTS, run this, and click the markers in the same order.

    python scripts/calibrate_homography.py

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

# EDIT THESE: each marker's position in the arm's frame, in mm, in click order.
TRAY_POINTS = [
    (150.0, -100.0),
    (150.0, 100.0),
    (300.0, 100.0),
    (300.0, -100.0),
]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--index", type=int, help="camera index (default: camera.index)")
    ap.add_argument("-c", "--config")
    args = ap.parse_args()

    cfg = Config.load(args.config)
    cap = cv2.VideoCapture(args.index if args.index is not None else cfg.camera.index)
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
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 4:
            clicks.append((x, y))
            cv2.circle(view, (x, y), 6, (0, 0, 255), -1)
            cv2.putText(view, str(len(clicks)), (x + 8, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

    print("click the markers in this order, Esc to cancel:")
    for i, point in enumerate(TRAY_POINTS, 1):
        print(f"  {i}. {point} mm")
    cv2.namedWindow("tray")
    cv2.setMouseCallback("tray", on_click)
    while len(clicks) < 4:
        cv2.imshow("tray", view)
        if cv2.waitKey(20) == 27:
            raise SystemExit("cancelled")
    cv2.destroyAllWindows()

    h = cv2.getPerspectiveTransform(
        np.array(clicks, dtype=np.float32), np.array(TRAY_POINTS, dtype=np.float32)
    )

    print("\nresidual on the four points:")
    worst = 0.0
    for (px, py), (mx, my) in zip(clicks, TRAY_POINTS):
        v = h @ np.array([px, py, 1.0])
        gx, gy = v[0] / v[2], v[1] / v[2]
        err = float(np.hypot(gx - mx, gy - my))
        worst = max(worst, err)
        print(f"  ({mx:7.1f}, {my:7.1f}) -> ({gx:7.1f}, {gy:7.1f})   {err:5.2f} mm")
    print(f"worst {worst:.2f} mm — remeasure if this is over a millimetre or two")

    print("\npaste into config.yaml under camera:\n")
    rows = ", ".join("[%.8g, %.8g, %.8g]" % tuple(row) for row in h)
    print(f"  homography: [{rows}]")


if __name__ == "__main__":
    main()
