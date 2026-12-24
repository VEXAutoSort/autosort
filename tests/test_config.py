"""config.yaml has to catch its own mistakes before a run starts, not during one."""
from __future__ import annotations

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
    cfg.ramp.lower_servo_id = cfg.bucket.servo_id
    with pytest.raises(ValueError, match="share a servo id"):
        cfg.validate()


def test_a_servo_tray_cannot_share_a_servo():
    cfg = Config.load()
    cfg.tray.driver = "servo"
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
    cfg.arm.ik["calibrated"] = True
    cfg.camera.homography_calibrated = False
    with pytest.raises(ValueError, match="homography"):
        cfg.check_hardware()

    cfg.camera.homography_calibrated = True
    cfg.check_hardware()


def test_an_unfitted_ik_blocks_a_hardware_run():
    cfg = Config.load()
    cfg.camera.homography_calibrated = True
    cfg.arm.ik["calibrated"] = False
    with pytest.raises(ValueError, match="calibrate_ik"):
        cfg.check_hardware()


def test_the_kasa_tray_needs_an_address():
    cfg = Config.load()
    cfg.tray.kasa_host = ""
    with pytest.raises(ValueError, match="kasa_host"):
        cfg.validate()


def test_a_pulse_too_short_for_the_plug_is_rejected():
    cfg = Config.load()
    cfg.tray.pulse_on_s = 0.05
    with pytest.raises(ValueError, match="pulse_on_s"):
        cfg.validate()


def test_the_approach_must_clear_the_tray_wall():
    cfg = Config.load()
    cfg.arm.ik["approach_clearance"] = 10
    with pytest.raises(ValueError, match="approach_clearance"):
        cfg.validate()


def test_the_whole_tray_floor_is_in_reach():
    """Every point of the flat floor, down at the grasp and up at the approach."""
    from autosort.kinematics import ArmModel

    cfg = Config.load()
    model = ArmModel.from_cfg(cfg.arm.ik)
    ik, tray = cfg.arm.ik, cfg.tray
    half = tray.floor_mm / 2
    for fx in (-1, -0.5, 0, 0.5, 1):
        for fy in (-1, -0.5, 0, 0.5, 1):
            x, y = tray.center_mm[0] + fx * half, tray.center_mm[1] + fy * half
            assert model.reachable(x, y, ik["grasp_z"], ik["grasp_z"] + ik["approach_clearance"]), \
                f"tray floor point ({x:.0f}, {y:.0f}) mm is out of reach"


def test_pick_and_place_budgets_agree_with_the_move_times():
    """The sim runs on pick_s and place_s; they must be what the moves add up to."""
    t = Config.load().arm.timing
    assert t["pick_s"] == pytest.approx(2 * t["grip_s"] + 3 * t["move_s"])
    assert t["place_s"] == pytest.approx(t["grip_s"] + 2 * t["move_s"])
