"""The run loop.

The arm and the ramp overlap: the ramp classifies and dispenses one piece while
the arm fetches the next. The one hard ordering is that the ramp must be clear
before the arm places on it, so the cycle waits there and nowhere else.

    arm    |--pick--||place|--pick--||place|--pick--|
    ramp             |---dispatch---||---dispatch---|
"""
from __future__ import annotations

import logging
import time
from collections import Counter
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass, field

from .config import Config

log = logging.getLogger("autosort.cycle")


@dataclass
class Report:
    sorted_pieces: int = 0
    rejected: int = 0
    doses: int = 0
    pick_failures: int = 0
    per_label: Counter = field(default_factory=Counter)
    seconds: float = 0.0

    @property
    def per_hour(self) -> float:
        return 3600.0 * self.sorted_pieces / self.seconds if self.seconds else 0.0

    @property
    def seconds_per_piece(self) -> float:
        return self.seconds / self.sorted_pieces if self.sorted_pieces else 0.0

    def __str__(self) -> str:
        counts = ", ".join(f"{k} {v}" for k, v in sorted(self.per_label.items()))
        # --fast strips the waits, so a rate from that run would be nonsense
        rate = (f" in {self.seconds / 60:.1f} min "
                f"({self.seconds_per_piece:.1f}s each, {self.per_hour:.0f}/hour)"
                if self.seconds > 1.0 else "")
        return (
            f"{self.sorted_pieces} sorted{rate}\n"
            f"  {self.doses} doses, {self.pick_failures} failed picks, "
            f"{self.rejected} to the reject bin\n"
            f"  {counts}"
        )


class Machine:
    """Every subsystem, real or simulated, in one place."""

    def __init__(self, cfg: Config, bus, bucket, tray, arm, ramp, camera, classifier):
        self.cfg = cfg
        self.bus = bus
        self.bucket = bucket
        self.tray = tray
        self.arm = arm
        self.ramp = ramp
        self.camera = camera
        self.classifier = classifier

    def start(self) -> None:
        self.bus.open()
        self.camera.open()
        self.classifier.connect()
        self.arm.connect()
        self.bucket.home()
        self.tray.home()
        self.ramp.home()
        self.arm.home()
        log.info("machine ready")

    def stop(self) -> None:
        # The shaker first: a motor left running flings the tray empty.
        for shutdown in (self.tray.stop, self.arm.home, self.arm.disconnect,
                         self.classifier.disconnect, self.camera.close, self.bus.close):
            try:
                shutdown()
            except Exception as exc:
                log.warning("during shutdown: %s", exc)
        log.info("machine stopped")


def run(machine: Machine) -> Report:
    """Sort until the bucket runs dry, the target is met, or picking keeps failing."""
    cfg = machine.cfg
    report = Report()
    started = time.monotonic()
    empty_doses = 0
    failures = 0
    pending: Future | None = None

    pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="ramp")
    try:
        while report.sorted_pieces < cfg.run.target_pieces:
            if failures >= cfg.run.max_pick_failures:
                log.warning("%d picks failed in a row, stopping", failures)
                break

            # 1. Restock. Dosing shakes the tray, so the ramp must be done first
            #    or the piece on it walks off.
            if _tray_count(machine) == 0:
                pending = _await(pending, report)
                if empty_doses >= cfg.bucket.empty_doses:
                    log.info("bucket empty: %d doses produced nothing", empty_doses)
                    break
                machine.bucket.release_dose()
                report.doses += 1
                machine.tray.vibrate()
                machine.tray.settle()
                empty_doses = empty_doses + 1 if _tray_count(machine) == 0 else 0
                continue

            empty_doses = 0

            # 2. Find a piece that is clear of its neighbours.
            grasp = _find_grasp(machine)
            if grasp is None:
                machine.tray.nudge()
                machine.tray.settle()
                failures += 1
                continue

            # 3. Pick it. The long step, and the one the ramp overlaps.
            if not machine.arm.pick(grasp):
                machine.tray.nudge()
                machine.tray.settle()
                failures += 1
                report.pick_failures += 1
                continue
            failures = 0

            # 4. The ramp has to be clear before the arm can let go onto it.
            pending = _await(pending, report)
            machine.arm.place_on_ramp()

            # 5. Classify and dispense while the arm goes back for the next piece.
            pending = pool.submit(_dispatch, machine)
            if not cfg.run.overlap:
                pending = _await(pending, report)

        pending = _await(pending, report)
    except KeyboardInterrupt:
        log.info("interrupted")
        _await(pending, report)
    finally:
        pool.shutdown(wait=True)
        report.seconds = time.monotonic() - started

    return report


def _dispatch(machine: Machine) -> tuple[str, float]:
    """Classify the piece on the ramp and send it to its bin."""
    label, margin, _shape = machine.classifier.classify_ramp()
    machine.ramp.rotate_to(label)
    machine.ramp.release()
    return label, margin


def _await(pending: Future | None, report: Report) -> None:
    """Wait for a dispatch to finish and record what it did."""
    if pending is None:
        return None
    label, _margin = pending.result()
    report.sorted_pieces += 1
    report.per_label[label] += 1
    if label == "unknown":
        report.rejected += 1
    return None


def _tray_count(machine: Machine) -> int:
    if hasattr(machine.camera, "tray_count"):      # simulated camera
        return machine.camera.tray_count()
    from .vision.locate import count_pieces

    return count_pieces(machine.camera.tray_view(), machine.camera.tray_background(),
                        machine.cfg.camera.diff_threshold)


def _find_grasp(machine: Machine):
    if hasattr(machine.camera, "tray_count"):      # simulated camera
        from .vision.locate import GraspPose

        return GraspPose(0.0, 0.0, 0.0, 10.0) if machine.camera.tray_count() else None
    from .vision.locate import find_grasp

    return find_grasp(machine.camera.tray_view(), machine.camera.tray_background(),
                      machine.cfg.camera.diff_threshold, machine.cfg.camera.px_per_mm,
                      machine.cfg.camera.homography, accept=_grasp_check(machine))


def _grasp_check(machine: Machine):
    """A grasp is worth trying only if the jaws clear the walls and the arm reaches."""
    from .kinematics import ArmModel
    from .vision.locate import grasp_fits_tray

    tray, arm = machine.cfg.tray, machine.cfg.arm
    model = ArmModel.from_cfg(arm.ik)
    above = arm.ik["grasp_z"] + arm.ik["approach_clearance"]

    def accept(g) -> bool:
        return (grasp_fits_tray(g, tray.center_mm, tray.floor_mm, tray.inner_mm,
                                arm.jaw_open_mm, arm.finger_mm)
                and model.reachable(g.x, g.y, arm.ik["grasp_z"], above))

    return accept
