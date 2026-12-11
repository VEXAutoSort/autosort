"""config.yaml has to catch its own mistakes before a run starts, not during one."""
from __future__ import annotations

import math

import pytest

from autosort.config import Config


def test_the_shipped_config_is_valid():
    Config.load().validate()


def test_every_label_has_a_bin():
    cfg = Config.load()
    for label in cfg.classifier.labels:
        assert label in cfg.ramp.bins


def test_a_label_without_a_bin_is_rejected():
    cfg = Config.load()
    cfg.classifier.labels = cfg.classifier.labels + ["washer"]
    with pytest.raises(ValueError, match="no ramp.bins angle"):
        cfg.validate()


def test_a_missing_reject_bin_is_rejected():
    cfg = Config.load()
    del cfg.ramp.bins["unknown"]
    cfg.classifier.labels = [l for l in cfg.classifier.labels if l != "unknown"]
    with pytest.raises(ValueError, match="reject bin"):
        cfg.validate()


def test_two_mechanisms_cannot_share_a_servo():
    cfg = Config.load()
    cfg.tray.servo_id = cfg.bucket.servo_id
    with pytest.raises(ValueError, match="share a servo id"):
        cfg.validate()


def test_uncalibrated_scale_is_rejected():
    cfg = Config.load()
    cfg.camera.px_per_mm = 0
    with pytest.raises(ValueError, match="px_per_mm"):
        cfg.validate()


def test_a_backwards_roi_is_rejected():
    cfg = Config.load()
    cfg.camera.tray_roi = [0.9, 0.1, 0.2, 0.8]
    with pytest.raises(ValueError, match="tray_roi"):
        cfg.validate()


def test_the_arm_needs_all_three_poses():
    cfg = Config.load()
    del cfg.arm.poses["ramp_place"]
    with pytest.raises(ValueError, match="ramp_place"):
        cfg.validate()


def test_catalog_path_resolves_from_the_repo_not_the_cwd():
    cfg = Config.load()
    assert cfg.catalog_path().exists()


def test_an_uncalibrated_homography_blocks_a_hardware_run():
    cfg = Config.load()
    cfg.camera.homography_calibrated = False
    with pytest.raises(ValueError, match="homography"):
        cfg.check_hardware()

    cfg.camera.homography_calibrated = True
    cfg.check_hardware()


def test_the_homography_puts_the_whole_tray_in_reach():
    """Every tray corner has to be inside the arm's reach."""
    import numpy as np

    cfg = Config.load()
    cam, ik = cfg.camera, cfg.arm.ik
    h = np.asarray(cfg.camera.homography, dtype=float)
    w_px = (cam.tray_roi[2] - cam.tray_roi[0]) * cam.width
    h_px = (cam.tray_roi[3] - cam.tray_roi[1]) * cam.height
    limit = math.sqrt((ik["link_1"] + ik["link_2"]) ** 2
                      - (ik["base_height"] - ik["surface_z"]) ** 2) + ik["tool_len"]

    for px, py in ((0, 0), (w_px, 0), (0, h_px), (w_px, h_px)):
        v = h @ np.array([px, py, 1.0])
        x, y = v[0] / v[2], v[1] / v[2]
        assert math.hypot(x, y) <= limit, f"tray corner ({px}, {py}) is out of reach"


def test_the_arm_budgets_match_its_waypoint_waits():
    """pick_s and place_s drive the sim; move_s and grip_s drive the real arm.
    If they drift apart the sim stops predicting the machine."""
    t = Config.load().arm.timing
    assert t["pick_s"] == pytest.approx(2 * t["grip_s"] + 3 * t["move_s"])
    assert t["place_s"] == pytest.approx(t["grip_s"] + 2 * t["move_s"])


def test_the_arm_and_the_mechanism_bus_are_different_ports():
    """Two USB adapters. Pointing both at one port silently drives the wrong servos."""
    cfg = Config.load()
    assert cfg.bus.port != cfg.arm.port
    cfg.bus.port = cfg.arm.port
    with pytest.raises(ValueError, match="own adapter"):
        cfg.validate()


def test_the_shake_is_tunable_from_config():
    """Amplitude and rate are what you adjust when the tray throws pieces off."""
    cfg = Config.load()
    assert cfg.tray.shake_deg > 0
    assert cfg.tray.shake_hz > 0
