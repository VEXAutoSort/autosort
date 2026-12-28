"""Bucket, tray and ramp. The bucket and ramp are servos on the shared bus; the
tray's shaker is a smart-plug motor (or a servo), see shaker.py."""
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
    """The vibrating tray. Pulses its shaker to spread a dropped dose into separate
    pieces, and again, shorter, to reshuffle after a failed pick.

    The shaker is a smart-plug motor or a servo (see shaker.py); the tray only
    decides how many pulses. `settle_s` after the last pulse lets the motor coast
    down and the plate stop before the camera looks.
    """

    def __init__(self, cfg: TrayCfg, shaker):
        self.cfg = cfg
        self.shaker = shaker

    def home(self) -> None:
        self.shaker.open()

    def vibrate(self, pulses: int | None = None) -> None:
        n = self.cfg.dose_pulses if pulses is None else pulses
        log.info("tray: %d pulse(s) of %.1fs", n, self.cfg.pulse_on_s)
        self.shaker.pulses(n, self.cfg.pulse_on_s, self.cfg.pulse_off_s)

    def nudge(self) -> None:
        """A short shake to reshuffle the pile after a failed pick."""
        self.vibrate(self.cfg.nudge_pulses)

    def settle(self) -> None:
        time.sleep(self.cfg.settle_s)

    def stop(self) -> None:
        self.shaker.close()


def make_shaker(cfg: TrayCfg, bus: Bus):
    """The shaker tray.driver names."""
    from .shaker import KasaShaker, ServoShaker

    if cfg.driver == "kasa":
        return KasaShaker(cfg.kasa_host)
    return ServoShaker(bus, cfg.servo_id, cfg.shake_deg, cfg.shake_hz)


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
