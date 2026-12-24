"""Top-down IK for the SO-101, and the fit that calibrates it on the real arm."""
from __future__ import annotations

import math
import random

import pytest

from autosort.kinematics import ArmModel, Unreachable, fit, fold_90


def a_real_arm() -> ArmModel:
    """An arm whose horns went on any old way: what calibrate_ik has to discover."""
    return ArmModel(
        base_height=95.0, shoulder_x=28.0,
        signs={"shoulder_pan": -1, "shoulder_lift": -1, "elbow_flex": 1,
               "wrist_flex": -1, "wrist_roll": 1},
        offsets={"shoulder_pan": 3.0, "shoulder_lift": -12.0, "elbow_flex": 85.0,
                 "wrist_flex": 7.0, "wrist_roll": 0.0},
    )


def test_ik_then_fk_lands_on_the_target():
    arm = a_real_arm()
    rng = random.Random(0)
    for _ in range(50):
        x, y, z = rng.uniform(100, 200), rng.uniform(-70, 70), rng.uniform(-2, 50)
        tip = arm.fk(arm.ik(x, y, z, yaw=rng.uniform(-3, 3)))
        assert math.dist(tip, (x, y, z)) < 1e-6


def test_the_tool_points_straight_down():
    arm = ArmModel()
    g = arm.ik_geometric(160, 30, 0)
    pitch = g["shoulder_lift"] + g["elbow_flex"] + g["wrist_flex"]
    assert pitch == pytest.approx(-90.0)


def test_the_elbow_is_up():
    """Elbow above the shoulder-to-wrist line, so the forearm comes down onto the
    tray instead of sweeping through it."""
    arm = ArmModel()
    g = arm.ik_geometric(160, 0, 0)
    a1 = math.radians(g["shoulder_lift"])
    elbow_z = arm.base_height + arm.link_1 * math.sin(a1)
    assert elbow_z > arm.base_height


def test_jaw_angle_is_relative_to_the_arm_and_folded():
    arm = ArmModel()
    # piece straight ahead, jaws to close along the arm's radial line: no roll
    assert arm.ik_geometric(160, 0, 0, yaw=0.0)["wrist_roll"] == pytest.approx(0.0)
    # piece off to the left at 45 deg, jaws along the same radial line: still none
    assert arm.ik_geometric(120, 120, 0, yaw=math.radians(45))["wrist_roll"] == pytest.approx(0.0)
    # symmetric jaws: 170 deg and -10 deg are the same grasp
    assert fold_90(170.0) == pytest.approx(-10.0)
    assert -90.0 <= fold_90(95.0) < 90.0


def test_out_of_reach_is_refused_not_guessed():
    arm = ArmModel()
    with pytest.raises(Unreachable):
        arm.ik_geometric(600, 0, 0)
    assert not arm.reachable(600, 0, 0)


def test_far_pieces_tilt_the_tool_only_when_they_must():
    arm = ArmModel()
    _, _, near = arm.solve_pick(150, 0, 0, 50)
    assert near == -90.0
    straight_down_only = ArmModel(pitches=(-90.0,))
    far_x = next(x for x in range(150, 400) if not straight_down_only.reachable(x, 0, 0, 50))
    _, down, far = arm.solve_pick(far_x, 0, 0, 50)
    assert far in (-80.0, -70.0)
    assert math.dist(arm.fk(down), (far_x, 0, 0)) < 1e-6


def taught_samples(arm: ArmModel, seed: int = 1):
    """What calibrate_ik records: the tip held on each tray mark, by hand, so
    never quite vertical, with servo noise and ruler error on the marks."""
    rng = random.Random(seed)
    cx, cy = 150.0, 0.0
    samples = []
    for dx in (-50, 0, 50):
        for dy in (-50, 0, 50):
            x, y = cx + dx, cy + dy
            g = arm.ik_geometric(x, y, 0.0, pitch_deg=-90 + rng.uniform(-12, 12))
            servo = {k: v + rng.gauss(0, 0.3) for k, v in arm.to_servo(g).items()}
            samples.append((servo, (x + rng.gauss(0, 0.7), y + rng.gauss(0, 0.7), 0.0)))
    return samples


def test_the_fit_finds_signs_and_offsets():
    truth = a_real_arm()
    result = fit(taught_samples(truth), ArmModel())

    assert result.rms_mm < 2.0
    for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"):
        assert result.model.signs[j] == truth.signs[j], j
        assert result.model.offsets[j] == pytest.approx(truth.offsets[j], abs=3.0), j


def test_the_fitted_arm_hits_the_whole_tray():
    """The point of calibrating: anywhere on the floor, not just at the marks."""
    truth = a_real_arm()
    fitted = fit(taught_samples(truth), ArmModel()).model
    rng = random.Random(5)
    worst = 0.0
    for _ in range(200):
        x, y = rng.uniform(85, 215), rng.uniform(-65, 65)
        worst = max(worst, math.dist(truth.fk(fitted.ik(x, y, 0.0)), (x, y, 0.0)))
    assert worst < 3.0, f"worst miss {worst:.1f} mm"


@pytest.mark.parametrize("signs", [(1, 1, 1, 1), (-1, -1, 1, -1), (1, -1, -1, -1), (-1, 1, -1, 1)])
@pytest.mark.parametrize("seed", [1, 2, 3])
def test_the_fit_never_comes_out_upside_down(signs, seed):
    """All the marks are on the floor, so an arm mirrored below the tray fits them
    just as well. Taking that one drives the gripper down when asked to lift."""
    truth = a_real_arm()
    truth.signs.update(zip(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"), signs))
    model = fit(taught_samples(truth, seed), ArmModel()).model
    assert model.base_height > 0
    lifted = model.ik(150, 0, 50)
    assert math.dist(truth.fk(lifted), (150, 0, 50)) < 5.0
    # and it is a pose the servos can go to, not the same one a whole turn away
    for joint, deg in truth.ik(150, 0, 50).items():
        if joint != "wrist_roll":
            assert lifted[joint] == pytest.approx(deg, abs=10.0), joint


@pytest.mark.parametrize("deg_x, deg_y", [(0, 2), (0, -3), (2, 0), (-2, 2)])
def test_a_shimmed_tray_that_leans_against_the_arm(deg_x, deg_y):
    """The tray gets shimmed level on a table that sags, so it is not parallel to
    the arm. The fit has to learn that, or one side is grabbed too high."""
    truth = a_real_arm()
    sx, sy = math.tan(math.radians(deg_x)), math.tan(math.radians(deg_y))

    def floor(x, y):
        return sx * (x - 150) + sy * y

    rng = random.Random(4)
    samples = []
    for dx in (-50, 0, 50):
        for dy in (-50, 0, 50):
            g = truth.ik_geometric(150 + dx, dy, floor(150 + dx, dy),
                                   pitch_deg=-90 + rng.uniform(-12, 12))
            servo = {k: v + rng.gauss(0, 0.2) for k, v in truth.to_servo(g).items()}
            samples.append((servo, (150.0 + dx, float(dy), 0.0)))

    model = fit(samples, ArmModel()).model
    for dx in (-60, 0, 60):
        for dy in (-60, 0, 60):
            x, y, z = truth.fk(model.ik(150 + dx, dy, -1.5))
            assert abs(z - floor(x, y) + 1.5) < 2.0


def test_the_fit_needs_enough_points():
    with pytest.raises(ValueError):
        fit(taught_samples(a_real_arm())[:3], ArmModel())


def test_calibrate_ik_refits_saved_points_and_writes_config(tmp_path):
    """The script end to end, minus the arm: saved points in, config.yaml out,
    with its comments intact."""
    import json
    import shutil
    import subprocess
    import sys
    from pathlib import Path

    from autosort.config import Config

    root = Path(__file__).resolve().parent.parent
    cfg_path = tmp_path / "config.yaml"
    shutil.copy(root / "config.yaml", cfg_path)
    truth = a_real_arm()
    saved = tmp_path / "taught.json"
    saved.write_text(json.dumps({
        "samples": [{"servo": s, "target": list(t)} for s, t in taught_samples(truth)],
        "roll": {"sign": -1.0, "offset": 12.5},
    }))

    out = subprocess.run([sys.executable, str(root / "scripts" / "calibrate_ik.py"),
                          "-c", str(cfg_path), "--from", str(saved)],
                         capture_output=True, text=True, check=True)
    assert "rms" in out.stdout

    ik = Config.load(cfg_path).arm.ik
    assert ik["calibrated"] is True
    assert ik["signs"]["shoulder_lift"] == -1
    assert ik["offsets"]["wrist_roll"] == pytest.approx(12.5)
    assert ik["offsets"]["elbow_flex"] == pytest.approx(85.0, abs=3.0)
    assert "Fitted by scripts/calibrate_ik.py" in cfg_path.read_text()
