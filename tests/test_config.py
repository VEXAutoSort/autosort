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
