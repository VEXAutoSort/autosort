"""Find a piece on the tray and work out where to grab it.

Segment the tray, take the biggest blob that is clear of its neighbours, find its
long axis with PCA, and grasp across the narrow dimension. No training data: the
pieces are rigid and the tray is plain, which is exactly the case where measuring
beats learning.
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass

from .measure import segment

log = logging.getLogger("autosort.vision")

MIN_AREA_PX = 150        # smaller blobs are noise
MIN_CLEARANCE_PX = 12    # a piece this close to a neighbour is not safely pickable
MAX_GRASP_MM = 34.0      # wider than the gripper can open


@dataclass
class GraspPose:
    """Where to put the gripper, in tray millimetres."""

    x: float
    y: float
    theta: float     # yaw that closes the jaws across the piece, radians
    width_mm: float  # how wide the piece is across that axis

    def __str__(self) -> str:
        return (f"({self.x:.1f}, {self.y:.1f}) mm  "
                f"yaw {math.degrees(self.theta):+.0f} deg  across {self.width_mm:.1f} mm")


def count_pieces(frame, background, threshold: int) -> int:
    """How many separate pieces are on the tray. Drives the empty-bucket check."""
    import cv2

    mask = segment(frame, background, threshold)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return sum(1 for c in contours if cv2.contourArea(c) >= MIN_AREA_PX)


def find_grasp(frame, background, threshold: int, px_per_mm: float,
               homography=None) -> GraspPose | None:
    """Pick the most isolated piece on the tray and return how to grab it."""
    import cv2
    import numpy as np

    mask = segment(frame, background, threshold)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    pieces = [c for c in contours if cv2.contourArea(c) >= MIN_AREA_PX]
    if not pieces:
        return None

    best = _pick_target(pieces)
    if best is None:
        log.info("tray has pieces but none are clear of their neighbours")
        return None

    points = best.reshape(-1, 2).astype(np.float32)
    mean, eigenvectors = cv2.PCACompute(points, mean=None)
    cx, cy = mean[0]
    short_axis = eigenvectors[1]

    spread = (points - mean) @ short_axis
    width_px = float(spread.max() - spread.min())
    width_mm = width_px / px_per_mm
    if width_mm > MAX_GRASP_MM:
        log.info("piece is %.1f mm across, wider than the gripper opens", width_mm)
        return None

    x, y = _to_tray_mm(cx, cy, px_per_mm, homography)
    theta = math.atan2(short_axis[1], short_axis[0])
    return GraspPose(x=x, y=y, theta=theta, width_mm=width_mm)


def _pick_target(pieces):
    """The biggest piece that has empty space around it, or None if all are crowded.

    Clearance is the gap between bounding boxes, not between centres: two pieces
    touching each other have centres well apart but no gap, and grasping there
    picks up both. Among the pieces that are clear, the largest is the steadiest
    to grab, and picking by size keeps the choice deterministic.
    """
    import cv2

    boxes = [cv2.boundingRect(c) for c in pieces]
    clear = []
    for i, box in enumerate(boxes):
        gap = min((_box_gap(box, other) for j, other in enumerate(boxes) if j != i),
                  default=float("inf"))
        if gap >= MIN_CLEARANCE_PX:
            clear.append(pieces[i])

    return max(clear, key=cv2.contourArea) if clear else None


def _box_gap(a, b) -> float:
    """Shortest distance between two axis-aligned boxes. Zero if they overlap."""
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    dx = max(0, ax - (bx + bw), bx - (ax + aw))
    dy = max(0, ay - (by + bh), by - (ay + ah))
    return math.hypot(dx, dy)


def _to_tray_mm(px: float, py: float, px_per_mm: float, homography) -> tuple[float, float]:
    """Pixel to tray millimetres. With no homography this is just a scale."""
    import numpy as np

    if homography is None:
        return px / px_per_mm, py / px_per_mm

    h = np.asarray(homography, dtype=float)
    if np.allclose(h, np.eye(3)):
        return px / px_per_mm, py / px_per_mm

    v = h @ np.array([px, py, 1.0])
    return float(v[0] / v[2]), float(v[1] / v[2])
