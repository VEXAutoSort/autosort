"""The run loop: does a bucket of pieces come out the other end, correctly counted."""
from __future__ import annotations

import pytest

from autosort.config import Config
from autosort.cycle import Machine, run
from autosort.hardware.sim import build


def machine(pieces: int, **overrides) -> tuple[Machine, object]:
    cfg = Config.load()
    cfg.run.target_pieces = pieces
    for key, value in overrides.items():
        setattr(cfg.run, key, value)
    world, parts = build(cfg, pieces=pieces, seed=1, fast=True)
    return Machine(cfg, **parts), world


def test_sorts_the_whole_bucket():
    m, world = machine(40)
    m.start()
    report = run(m)
    m.stop()

    assert report.sorted_pieces == 40
    assert sum(report.per_label.values()) == 40
    assert not world.bucket
    assert world.on_ramp is None


def test_every_piece_lands_in_a_real_bin():
    m, _ = machine(30)
    m.start()
    report = run(m)
    m.stop()

    for label in report.per_label:
        assert label in m.cfg.ramp.bins


def test_overlap_and_sequential_agree_on_the_count():
    overlapped, _ = machine(25)
    overlapped.start()
    a = run(overlapped)
    overlapped.stop()

    sequential, _ = machine(25, overlap=False)
    sequential.start()
    b = run(sequential)
    sequential.stop()

    assert a.sorted_pieces == b.sorted_pieces == 25


def test_stops_when_the_bucket_runs_dry():
    cfg = Config.load()
    cfg.run.target_pieces = 500           # far more than the bucket holds
    world, parts = build(cfg, pieces=18, seed=3, fast=True)
    m = Machine(cfg, **parts)
    m.start()
    report = run(m)
    m.stop()

    assert report.sorted_pieces == 18
    assert report.doses >= 2              # 18 pieces needs more than one dose of 15


def test_ramp_is_clear_before_the_arm_places():
    """The one ordering the overlap must not break."""
    cfg = Config.load()
    cfg.run.target_pieces = 20
    world, parts = build(cfg, pieces=20, seed=7, fast=True)

    arm = parts["arm"]
    original = arm.place_on_ramp

    def checked_place():
        assert world.on_ramp is None, "arm placed onto an occupied ramp"
        original()

    arm.place_on_ramp = checked_place
    m = Machine(cfg, **parts)
    m.start()
    run(m)
    m.stop()


def test_unknown_pieces_go_to_the_reject_bin():
    m, _ = machine(60)
    m.start()
    report = run(m)
    m.stop()

    assert report.rejected == report.per_label.get("unknown", 0)
    assert report.rejected > 0, "the simulated classifier should miss a few in 60"


def test_report_arithmetic():
    m, _ = machine(20)
    m.start()
    report = run(m)
    m.stop()

    assert report.seconds > 0
    assert report.per_hour == pytest.approx(3600 * report.sorted_pieces / report.seconds)


def test_dropping_a_dose_does_not_shake_the_tray():
    """Only a stuck pick shakes it: with every pick working, the tray never moves."""
    cfg = Config.load()
    _world, parts = build(cfg, pieces=18, fast=True)
    shakes = []
    parts["tray"].nudge = lambda: shakes.append(1)
    parts["arm"].PICK_SUCCESS = 1.0
    report = run(Machine(cfg, **parts))
    assert report.doses >= 2 and report.sorted_pieces == 18
    assert shakes == []
