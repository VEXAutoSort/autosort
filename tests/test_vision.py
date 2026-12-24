"""Measurement and matching, on drawn shapes with known dimensions."""
from __future__ import annotations

import math
import time

import cv2
import numpy as np
import pytest

from autosort.config import Config
from autosort.vision import Catalog, count_pieces, find_grasp, measure, segment

PX_PER_MM = 8.0
THRESHOLD = 60


def blank():
    return np.full((420, 640, 3), 240, np.uint8)


def mm(v: float) -> int:
    return int(round(v * PX_PER_MM))


def test_empty_stage_measures_nothing():
    bg = blank()
    assert measure(segment(bg.copy(), bg, THRESHOLD), PX_PER_MM) is None


def test_a_drawn_bar_measures_its_real_size():
    bg = blank()
    frame = bg.copy()
    cv2.rectangle(frame, (200, 180), (200 + mm(25.4), 180 + mm(6.35)), (40, 40, 40), -1)

    shape = measure(segment(frame, bg, THRESHOLD), PX_PER_MM)
    assert shape.length_mm == pytest.approx(25.4, abs=0.5)
    assert shape.width_mm == pytest.approx(6.35, abs=0.5)
    assert shape.extent == pytest.approx(1.0, abs=0.05)


def test_a_disc_reads_as_round_and_a_toothed_disc_does_not():
    bg = blank()

    disc = bg.copy()
    cv2.circle(disc, (320, 210), mm(10), (40, 40, 40), -1)
    smooth = measure(segment(disc, bg, THRESHOLD), PX_PER_MM)

    gear = bg.copy()
    cv2.circle(gear, (320, 210), mm(9), (40, 40, 40), -1)
    for a in np.linspace(0, 2 * math.pi, 24, endpoint=False):
        cv2.circle(gear, (320 + int(mm(9.6) * math.cos(a)), 210 + int(mm(9.6) * math.sin(a))),
                   mm(0.9), (40, 40, 40), -1)
    toothed = measure(segment(gear, bg, THRESHOLD), PX_PER_MM)

    assert smooth.circularity > toothed.circularity
    assert smooth.solidity > toothed.solidity


def test_a_piece_touching_the_frame_edge_is_refused():
    bg = blank()
    frame = bg.copy()
    cv2.rectangle(frame, (600, 180), (639, 180 + mm(6)), (40, 40, 40), -1)
    assert measure(segment(frame, bg, THRESHOLD), PX_PER_MM) is None


def test_counting_pieces_on_the_tray():
    bg = blank()
    frame = bg.copy()
    for x in (120, 280, 440):
        cv2.circle(frame, (x, 210), mm(5), (40, 40, 40), -1)
    assert count_pieces(frame, bg, THRESHOLD) == 3


def test_grasp_closes_across_the_narrow_dimension():
    """The bar is the larger piece, so it is the one chosen, and the jaws close
    across its 6 mm width rather than along its 30 mm length."""
    bg = blank()
    frame = bg.copy()
    cv2.rectangle(frame, (150, 190), (150 + mm(30), 190 + mm(6)), (40, 40, 40), -1)
    cv2.circle(frame, (520, 330), mm(3), (40, 40, 40), -1)   # a smaller neighbour, far away

    grasp = find_grasp(frame, bg, THRESHOLD, PX_PER_MM)
    assert grasp is not None
    assert grasp.width_mm == pytest.approx(6.0, abs=1.0)


def test_crowded_tray_offers_no_grasp():
    """Separate pieces, but packed closer than the gripper jaws need."""
    bg = blank()
    frame = bg.copy()
    for x in (280, 316, 352):            # 36 px apart, 32 px wide -> 4 px gaps
        cv2.circle(frame, (x, 210), mm(2), (40, 40, 40), -1)
    assert find_grasp(frame, bg, THRESHOLD, PX_PER_MM) is None


def test_a_merged_pair_is_caught_by_the_classifier_not_the_grasp():
    """Two touching pieces read as one blob, and a silhouette cannot reliably tell
    that from a single odd-shaped part. So the grasp goes ahead, and the catch is
    downstream: the ramp measures something no catalog entry matches, and it goes
    to the reject bin to be dropped again."""
    bg = blank()
    frame = bg.copy()
    cv2.circle(frame, (300, 210), mm(6), (40, 40, 40), -1)
    cv2.circle(frame, (300 + mm(9), 210), mm(6), (40, 40, 40), -1)

    assert find_grasp(frame, bg, THRESHOLD, PX_PER_MM) is not None

    merged = measure(segment(frame, bg, THRESHOLD), PX_PER_MM)
    catalog = Catalog.load(Config.load().catalog_path())
    match = catalog.match(merged)
    assert match.distance > Config.load().classifier.max_distance


def test_a_blob_too_wide_for_the_jaws_is_refused():
    bg = blank()
    frame = bg.copy()
    cv2.circle(frame, (320, 210), mm(22), (40, 40, 40), -1)
    assert find_grasp(frame, bg, THRESHOLD, PX_PER_MM) is None


def test_the_shipped_catalog_loads_and_matches_itself():
    catalog = Catalog.load(Config.load().catalog_path())
    assert catalog.entries

    for entry in catalog.entries[:12]:
        shape = _shape_from(entry)
        match = catalog.match(shape)
        assert match.entry.label == entry.label, f"{entry.name} matched {match.entry.name}"


def _shape_from(entry):
    from autosort.vision.measure import Shape

    defaults = dict(length_mm=0.0, width_mm=0.0, area_mm2=0.0, extent=0.8,
                    circularity=0.8, solidity=0.95, holes=0)
    defaults.update(entry.values)
    return Shape(**defaults)


def test_two_threads_never_grab_from_the_camera_at_once():
    """The cycle reads the tray while the classifier reads the ramp."""
    import threading

    from autosort.vision.camera import Camera

    inside = 0
    overlapped = False

    class FakeCap:
        def read(self):
            nonlocal inside, overlapped
            inside += 1
            if inside > 1:
                overlapped = True
            time.sleep(0.001)
            inside -= 1
            return True, blank()

    cam = Camera(Config.load().camera)
    cam._cap = FakeCap()

    threads = [threading.Thread(target=cam.grab) for _ in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()

    assert not overlapped


def test_the_camera_prefers_a_by_id_path_and_falls_back_to_the_index():
    """Indices shuffle on replug; the path is what survives a reboot."""
    from autosort.vision.camera import Camera

    cfg = Config.load().camera
    cam = Camera(cfg)

    cfg.device = "/dev/v4l/by-id/does-not-exist-on-this-machine"
    assert cam.source() == cfg.index

    cfg.device = __file__          # any path that does exist
    assert cam.source() == __file__

    cfg.device = None
    assert cam.source() == cfg.index


# --- the vibrating tray: walls, the cove, and the arm's frame ------------------

def test_a_wall_ghost_is_not_a_piece():
    """The sprung plate never comes back to exactly where it was in the empty
    photo, so the wall edge shows up as a thin line in the difference."""
    bg = blank()
    frame = bg.copy()
    cv2.rectangle(frame, (0, 0), (639, 3), (40, 40, 40), -1)          # top wall, 4 px
    cv2.rectangle(frame, (0, 0), (3, 419), (40, 40, 40), -1)          # and the left, an L
    assert count_pieces(frame, bg, THRESHOLD) == 0
    assert find_grasp(frame, bg, THRESHOLD, PX_PER_MM) is None


def test_a_piece_against_the_wall_counts_but_is_not_grabbed():
    """Counting it stops the bucket dosing again; not grabbing it keeps the jaws
    off the wall. The next pulse walks it down the cove."""
    bg = blank()
    frame = bg.copy()
    cv2.circle(frame, (8, 210), mm(5), (40, 40, 40), -1)
    assert count_pieces(frame, bg, THRESHOLD) == 1
    assert find_grasp(frame, bg, THRESHOLD, PX_PER_MM) is None


def test_the_jaw_angle_goes_through_the_homography():
    """The camera's axes are swapped and flipped relative to the arm's (as in the
    shipped homography). A bar lying along the image x axis lies along the arm's
    y axis, so the jaws must close along the arm's x axis."""
    bg = blank()
    frame = bg.copy()
    cv2.rectangle(frame, (250, 200), (250 + mm(30), 200 + mm(6)), (40, 40, 40), -1)
    h = [[0, -0.125, 200.0], [-0.125, 0, 40.0], [0, 0, 1]]           # 8 px/mm, swapped

    grasp = find_grasp(frame, bg, THRESHOLD, PX_PER_MM, homography=h)
    assert grasp is not None
    assert abs(math.cos(grasp.theta)) == pytest.approx(1.0, abs=0.02)


def test_grasps_too_close_to_the_wall_are_refused():
    from autosort.vision.locate import GraspPose, grasp_fits_tray

    def fits(x, y, theta):
        return grasp_fits_tray(GraspPose(x, y, theta, 6.0), center_mm=(150, 0),
                               floor_mm=138, inner_mm=154, jaw_open_mm=34, finger_mm=6)

    assert fits(150, 0, 0.0)                      # centre
    assert not fits(150 + 72, 0, 0.0)             # in the cove
    # 60 mm from centre: jaws closing toward the wall reach 60 + 23 > 77
    assert not fits(150 + 60, 0, 0.0)
    # same spot, jaws closing parallel to that wall: fine
    assert fits(150 + 60, 0, math.pi / 2)


def test_the_overhang_narrows_the_room_for_the_jaws():
    from autosort.config import Config
    from autosort.vision.locate import GraspPose, grasp_fits_tray

    cfg = Config.load()
    tray, arm = cfg.tray, cfg.arm

    def fits(dx, theta):
        return grasp_fits_tray(GraspPose(tray.center_mm[0] + dx, tray.center_mm[1], theta, 6.0),
                               tray.center_mm, tray.floor_mm, tray.inner_mm,
                               arm.jaw_open_mm, arm.finger_mm)

    # plate v13: the overhang ends 72 mm from the centre and an open jaw needs 23
    assert fits(48, 0.0)
    assert not fits(51, 0.0)
    # at the very edge of the flat floor, jaws closing along the wall still fit
    assert fits(68, math.pi / 2)


def test_a_refused_piece_falls_through_to_the_next():
    bg = blank()
    frame = bg.copy()
    cv2.circle(frame, (150, 210), mm(6), (40, 40, 40), -1)     # bigger, but refused
    cv2.circle(frame, (480, 210), mm(4), (40, 40, 40), -1)
    grasp = find_grasp(frame, bg, THRESHOLD, PX_PER_MM, accept=lambda g: g.x > 300 / PX_PER_MM)
    assert grasp is not None
    assert grasp.x == pytest.approx(480 / PX_PER_MM, abs=1.0)
