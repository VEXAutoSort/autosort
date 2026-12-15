"""Find a piece on the tray and work out where to grab it.

Segment the tray, take the biggest blob that is clear of its neighbours, find its
long axis with PCA, and grasp across the narrow dimension.

Everything returned is in the arm's frame: the point goes through the homography,
and so does the jaw direction, because the camera's axes are not the arm's.
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass

from .measure import segment

log = logging.getLogger("autosort.vision")

MIN_AREA_PX = 150        # smaller blobs are noise
MIN_CLEARANCE_MM = 4.0   # a piece this close to a neighbour is not safely pickable
MAX_GRASP_MM = 34.0      # wider than the gripper can open
EDGE_PX = 2              # a blob this close to the crop edge is the wall or half a piece
SLIVER_PX = 4.0          # mean thickness below this is a wall ghost; a screw shank is ~13 px


@dataclass
class GraspPose:
    """Where to put the gripper, in tray millimetres."""

    x: float
    y: float
    theta: float     # direction the jaws close along, radians, arm frame
    width_mm: float  # how wide the piece is across that axis

    def __str__(self) -> str:
        return (f"({self.x:.1f}, {self.y:.1f}) mm  "
                f"yaw {math.degrees(self.theta):+.0f} deg  across {self.width_mm:.1f} mm")


def _pieces(frame, background, threshold: int, include_edge: bool = False):
    """Blobs big enough to be pieces.

    The plate moves a little on its springs every time it shakes, so the wall
    never lands exactly where it was in the empty-tray photo and shows up in the
    difference as a thin sliver along the crop edge. Slivers are always dropped.
    Other blobs touching the edge are pieces up against the wall: they count as
    pieces (so the bucket does not dose again) but are not grabbed, because the
    camera only half sees them and the jaws would hit the wall.
    """
    import cv2

    mask = segment(frame, background, threshold)
    h, w = mask.shape[:2]
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    keep = []
    for c in contours:
        if cv2.contourArea(c) < MIN_AREA_PX:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if x <= EDGE_PX or y <= EDGE_PX or x + bw >= w - EDGE_PX or y + bh >= h - EDGE_PX:
            # area / (w + h) is about the thickness of a line or an L along the edge
            if not include_edge or cv2.contourArea(c) / (bw + bh) < SLIVER_PX:
                continue
        keep.append(c)
    return keep


def count_pieces(frame, background, threshold: int) -> int:
    """How many separate pieces are on the tray. Drives the empty-bucket check."""
    return len(_pieces(frame, background, threshold, include_edge=True))


def find_grasp(frame, background, threshold: int, px_per_mm: float,
               homography=None, accept=None) -> GraspPose | None:
    """Pick the biggest piece that is clear of its neighbours and that `accept`
    (a GraspPose -> bool check, such as reach or the tray wall) allows."""
    import cv2

    pieces = _pieces(frame, background, threshold)
    if not pieces:
        return None

    clear = _clear_pieces(pieces, MIN_CLEARANCE_MM * px_per_mm)
    if not clear:
        log.info("tray has pieces but none are clear of their neighbours")
        return None

    for piece in sorted(clear, key=cv2.contourArea, reverse=True):
        grasp = _grasp_for(piece, px_per_mm, homography)
        if grasp is None:
            continue
        if accept is not None and not accept(grasp):
            log.info("skipping a piece at %s: too near the wall or out of reach", grasp)
            continue
        return grasp
    return None


def _grasp_for(piece, px_per_mm: float, homography) -> GraspPose | None:
    import cv2
    import numpy as np

    points = piece.reshape(-1, 2).astype(np.float32)
    mean, eigenvectors = cv2.PCACompute(points, mean=None)
    cx, cy = (float(v) for v in mean[0])
    short_axis = eigenvectors[1]

    spread = (points - mean) @ short_axis
    width_mm = float(spread.max() - spread.min()) / px_per_mm
    if width_mm > MAX_GRASP_MM:
        log.info("piece is %.1f mm across, wider than the gripper opens", width_mm)
        return None

    x, y = _to_tray_mm(cx, cy, px_per_mm, homography)
    # The jaw direction goes through the same mapping as the point: map a point a
    # few pixels along the short axis and take the direction between the two.
    ex, ey = _to_tray_mm(cx + 5 * float(short_axis[0]), cy + 5 * float(short_axis[1]),
                         px_per_mm, homography)
    theta = math.atan2(ey - y, ex - x)
    return GraspPose(x=x, y=y, theta=theta, width_mm=width_mm)


def grasp_fits_tray(grasp: GraspPose, center_mm, floor_mm: float, inner_mm: float,
                    jaw_open_mm: float, finger_mm: float) -> bool:
    """Whether the open jaws can come down around this piece without hitting a wall.

    The piece itself has to be on the flat floor, and each open jaw, plus its own
    thickness, has to land inside the walls. Assumes the tray's sides run along
    the arm's x and y axes, as docs/BENCH.md sets it up. A piece in the cove is
    left for the next pulse to walk inward.
    """
    dx, dy = grasp.x - center_mm[0], grasp.y - center_mm[1]
    if abs(dx) > floor_mm / 2 or abs(dy) > floor_mm / 2:
        return False
    reach = jaw_open_mm / 2 + finger_mm
    jx = reach * abs(math.cos(grasp.theta))
    jy = reach * abs(math.sin(grasp.theta))
    return abs(dx) + jx <= inner_mm / 2 and abs(dy) + jy <= inner_mm / 2


def _clear_pieces(pieces, min_gap_px: float):
    """The pieces with empty space around them.

    Clearance is the gap between bounding boxes, not between centres — two
    touching pieces have centres well apart but no gap, and grasping there picks
    up both.
    """
    import cv2

    boxes = [cv2.boundingRect(c) for c in pieces]
    clear = []
    for i, box in enumerate(boxes):
        gap = min((_box_gap(box, other) for j, other in enumerate(boxes) if j != i),
                  default=float("inf"))
        if gap >= min_gap_px:
            clear.append(pieces[i])
    return clear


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
