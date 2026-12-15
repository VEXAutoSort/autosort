"""Stand-ins for every mechanism, so `run.py --sim` exercises the real cycle with
nothing plugged in.

Timings come from config.yaml, so the sim reports the cycle time the machine is
being designed around. It does not simulate the camera or the IK, so it proves
the sequencing and nothing about the optics or the geometry.
"""
from __future__ import annotations

import logging
import random
import time

from ..config import Config
from ..vision.measure import Shape

log = logging.getLogger("autosort.sim")

# What a bucket of VEX hardware actually looks like, roughly, by count.
MIX = {
    "screw": 0.30,
    "nut": 0.25,
    "spacer": 0.20,
    "standoff": 0.12,
    "collar": 0.08,
    "gear": 0.05,
}


class SimBus:
    def open(self) -> None: ...
    def close(self) -> None: ...
    def move(self, servo_id: int, degrees: float, speed: int = 600) -> None: ...
    def torque(self, servo_id: int, on: bool) -> None: ...
    def read_degrees(self, servo_id: int) -> float:
        return 0.0


class SimMachine:
    """Shared world state: what is in the bucket and what is on the tray."""

    def __init__(self, cfg: Config, pieces: int, seed: int = 0, fast: bool = False):
        self.cfg = cfg
        self.rng = random.Random(seed)
        self.fast = fast
        self.bucket = [self._draw() for _ in range(pieces)]
        self.tray: list[str] = []
        self.held: str | None = None
        self.on_ramp: str | None = None

    def _draw(self) -> str:
        labels, weights = zip(*MIX.items())
        return self.rng.choices(labels, weights)[0]

    def wait(self, seconds: float) -> None:
        if not self.fast:
            time.sleep(seconds)


class SimBucket:
    def __init__(self, cfg, world: SimMachine):
        self.cfg, self.world = cfg, world

    def home(self) -> None: ...

    def release_dose(self) -> int:
        n = min(self.cfg.dose_pieces, len(self.world.bucket))
        for _ in range(n):
            self.world.tray.append(self.world.bucket.pop())
        self.world.wait(self.cfg.open_s)
        log.info("[sim] bucket released %d (%d left)", n, len(self.world.bucket))
        return n


class SimTray:
    def __init__(self, cfg, world: SimMachine):
        self.cfg, self.world = cfg, world

    def home(self) -> None: ...
    def stop(self) -> None: ...

    def vibrate(self, pulses: int | None = None) -> None:
        n = self.cfg.dose_pulses if pulses is None else pulses
        self.world.wait(n * self.cfg.pulse_on_s + (n - 1) * self.cfg.pulse_off_s)

    def nudge(self) -> None:
        self.vibrate(self.cfg.nudge_pulses)

    def settle(self) -> None:
        self.world.wait(self.cfg.settle_s)


class SimArm:
    """Picks succeed most of the time; the failures are what the retry path is for."""

    PICK_SUCCESS = 0.92

    def __init__(self, cfg, world: SimMachine):
        self.cfg, self.world = cfg, world

    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def home(self) -> None: ...
    def move_to(self, pose_name: str, hold_gripper: bool = False) -> None: ...

    def pick(self, grasp) -> bool:
        self.world.wait(self.cfg.timing["pick_s"])
        if not self.world.tray or self.world.rng.random() > self.PICK_SUCCESS:
            return False
        self.world.held = self.world.tray.pop()
        return True

    def place_on_ramp(self) -> None:
        self.world.wait(self.cfg.timing["place_s"])
        self.world.on_ramp = self.world.held
        self.world.held = None

    def drop_back(self) -> None:
        if self.world.held:
            self.world.tray.append(self.world.held)
            self.world.held = None

    def holding(self) -> bool:
        return self.world.held is not None


class SimRamp:
    def __init__(self, cfg, world: SimMachine):
        self.cfg, self.world = cfg, world
        self._angle = cfg.bins["unknown"]

    def home(self) -> None: ...

    def rotate_to(self, label: str) -> float:
        target = self.cfg.bins.get(label, self.cfg.bins["unknown"])
        seconds = abs(target - self._angle) / self.cfg.deg_per_s
        self.world.wait(seconds)
        self._angle = target
        return seconds

    def release(self) -> None:
        self.world.wait(self.cfg.lower_s + self.cfg.dwell_s + self.cfg.raise_s)
        self.world.on_ramp = None

    @property
    def angle(self) -> float:
        return self._angle


class SimCamera:
    """Reports what the simulated world holds instead of taking pictures."""

    def __init__(self, cfg, world: SimMachine):
        self.cfg, self.world = cfg, world

    def open(self) -> None: ...
    def close(self) -> None: ...
    def learn_background(self) -> None: ...

    def tray_count(self) -> int:
        return len(self.world.tray)


class SimClassifier:
    """Right most of the time. The rest land in the reject bin, as they should."""

    CORRECT = 0.94

    def __init__(self, cfg, world: SimMachine):
        self.cfg, self.world = cfg, world

    def connect(self) -> None: ...
    def disconnect(self) -> None: ...

    def classify_ramp(self):
        self.world.wait(self.cfg.settle_s)
        truth = self.world.on_ramp
        if truth is None:
            return "unknown", 0.0, None
        if self.world.rng.random() > self.CORRECT:
            return "unknown", 0.21, _fake_shape()
        return truth, round(self.world.rng.uniform(0.72, 0.98), 2), _fake_shape()


def _fake_shape() -> Shape:
    return Shape(length_mm=21.6, width_mm=19.2, area_mm2=326.0,
                 extent=0.78, circularity=0.88, solidity=0.98, holes=0)


def build(cfg: Config, pieces: int, seed: int = 0, fast: bool = False):
    """Every simulated part of the machine, ready for Machine()."""
    world = SimMachine(cfg, pieces, seed, fast)
    return world, dict(
        bus=SimBus(),
        bucket=SimBucket(cfg.bucket, world),
        tray=SimTray(cfg.tray, world),
        arm=SimArm(cfg.arm, world),
        ramp=SimRamp(cfg.ramp, world),
        camera=SimCamera(cfg.camera, world),
        classifier=SimClassifier(cfg.classifier, world),
    )
