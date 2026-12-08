"""The three simple mechanisms: bucket, tray, ramp.

Each one is a thin wrapper over a servo on the shared bus. They hold no state
beyond what they were told to do, so the cycle can reason about the machine
without knowing anything about servos.
"""
from __future__ import annotations

import logging
import time

from ..config import BucketCfg, RampCfg, TrayCfg
from .bus import Bus

log = logging.getLogger("autosort.hardware")


class Bucket:
    """One motor. Tips to drop roughly `dose_pieces` onto the tray, then closes."""

    def __init__(self, cfg: BucketCfg, bus: Bus):
        self.cfg = cfg
        self.bus = bus

    def home(self) -> None:
        self.bus.move(self.cfg.servo_id, self.cfg.closed_deg)

    def release_dose(self) -> int:
        """Tip, hold, close. Returns the nominal dose size for the run log."""
        log.info("bucket: releasing a dose (~%d pieces)", self.cfg.dose_pieces)
        self.bus.move(self.cfg.servo_id, self.cfg.open_deg)
        time.sleep(self.cfg.open_s)
        self.bus.move(self.cfg.servo_id, self.cfg.closed_deg)
        return self.cfg.dose_pieces


class Tray:
    """One motor. Vibrates the tray so a dropped dose spreads into separate pieces.

    The servo is driven back and forth a few degrees rather than spun; that is what
    makes it a shaker instead of a motor with an eccentric weight.
    """

    SHAKE_DEG = 6.0
    SHAKE_HZ = 12.0

    def __init__(self, cfg: TrayCfg, bus: Bus):
        self.cfg = cfg
        self.bus = bus

    def home(self) -> None:
        self.bus.move(self.cfg.servo_id, 0.0)

    def vibrate(self, seconds: float | None = None) -> None:
        seconds = self.cfg.vibrate_s if seconds is None else seconds
        log.info("tray: vibrating %.1fs", seconds)
        half_period = 1.0 / (2 * self.SHAKE_HZ)
        end = time.monotonic() + seconds
        sign = 1
        while time.monotonic() < end:
            self.bus.move(self.cfg.servo_id, sign * self.SHAKE_DEG, speed=0)
            time.sleep(half_period)
            sign = -sign
        self.bus.move(self.cfg.servo_id, 0.0)

    def nudge(self) -> None:
        """Short shake to reshuffle the pile after a failed pick."""
        self.vibrate(self.cfg.nudge_s)

    def settle(self) -> None:
        time.sleep(self.cfg.settle_s)


class Ramp:
    """Two motors. One rotates the ramp to a bin, the other lowers it to release.

    The piece sits on the ramp while the overhead camera classifies it, so the ramp
    must be level and still during classification.
    """

    def __init__(self, cfg: RampCfg, bus: Bus):
        self.cfg = cfg
        self.bus = bus
        self._angle = cfg.bins.get("unknown", 0.0)

    def home(self) -> None:
        self.bus.move(self.cfg.lower_servo_id, self.cfg.level_deg)
        self.bus.move(self.cfg.rotate_servo_id, self._angle)

    def rotate_to(self, label: str) -> float:
        """Swivel to a bin. Returns the seconds the move is expected to take."""
        target = self.cfg.bins.get(label, self.cfg.bins["unknown"])
        travel = abs(target - self._angle)
        seconds = travel / self.cfg.deg_per_s if self.cfg.deg_per_s else 0.0
        log.info("ramp: %s -> %.0f deg (%.1fs)", label, target, seconds)
        self.bus.move(self.cfg.rotate_servo_id, target)
        time.sleep(seconds)
        self._angle = target
        return seconds

    def release(self) -> None:
        """Lower, let the piece slide off, raise again."""
        self.bus.move(self.cfg.lower_servo_id, self.cfg.lowered_deg)
        time.sleep(self.cfg.lower_s + self.cfg.dwell_s)
        self.bus.move(self.cfg.lower_servo_id, self.cfg.level_deg)
        time.sleep(self.cfg.raise_s)

    @property
    def angle(self) -> float:
        return self._angle
