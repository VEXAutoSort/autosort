"""Load config.yaml into typed objects and check the things that would otherwise
fail halfway through a run."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

DEFAULT_PATH = Path(__file__).resolve().parent.parent / "config.yaml"


@dataclass
class RunCfg:
    target_pieces: int = 100
    max_pick_failures: int = 6
    overlap: bool = True


@dataclass
class BusCfg:
    port: str


@dataclass
class BucketCfg:
    servo_id: int
    closed_deg: float
    open_deg: float
    dose_pieces: int
    open_s: float
    empty_doses: int


@dataclass
class TrayCfg:
    servo_id: int
    vibrate_s: float
    nudge_s: float
    settle_s: float
    shake_deg: float = 6.0
    shake_hz: float = 12.0


@dataclass
class ArmCfg:
    port: str
    id: str
    pick_timeout_s: float
    gripper_empty_pos: float
    poses: dict[str, dict[str, float]]
    ik: dict[str, float]
    timing: dict[str, float]


@dataclass
class CameraCfg:
    index: int
    width: int
    height: int
    fps: int
    px_per_mm: float
    average_frames: int
    diff_threshold: int
    tray_roi: list[float]
    ramp_roi: list[float]
    homography: list[list[float]]
    device: str | None = None
    homography_calibrated: bool = False


@dataclass
class ClassifierCfg:
    catalog: str
    labels: list[str]
    max_distance: float
    min_confidence: float
    settle_s: float


@dataclass
class RampCfg:
    rotate_servo_id: int
    lower_servo_id: int
    level_deg: float
    lowered_deg: float
    deg_per_s: float
    lower_s: float
    raise_s: float
    dwell_s: float
    bins: dict[str, float]
    # The arm cannot reach the hub, so the chute is swung round to face it to
    # be loaded and comes back here between pieces.
    load_deg: float = 0.0
    load_radius: float = 0.0


@dataclass
class Config:
    run: RunCfg
    bus: BusCfg
    bucket: BucketCfg
    tray: TrayCfg
    arm: ArmCfg
    camera: CameraCfg
    classifier: ClassifierCfg
    ramp: RampCfg
    path: Path = field(default=DEFAULT_PATH)

    @staticmethod
    def load(path: str | Path | None = None) -> "Config":
        import yaml

        p = Path(path) if path else DEFAULT_PATH
        if not p.exists():
            raise FileNotFoundError(f"config not found: {p}")
        raw: dict[str, Any] = yaml.safe_load(p.read_text())

        cfg = Config(
            run=RunCfg(**raw.get("run", {})),
            bus=BusCfg(**raw["bus"]),
            bucket=BucketCfg(**raw["bucket"]),
            tray=TrayCfg(**raw["tray"]),
            arm=ArmCfg(**raw["arm"]),
            camera=CameraCfg(**raw["camera"]),
            classifier=ClassifierCfg(**raw["classifier"]),
            ramp=RampCfg(**raw["ramp"]),
            path=p,
        )
        cfg.validate()
        return cfg

    def validate(self) -> None:
        if self.camera.px_per_mm <= 0:
            raise ValueError("camera.px_per_mm must be > 0 — run scripts/calibrate_scale.py")

        # every label the classifier can produce needs somewhere to go, or a piece
        # becomes unroutable in the middle of a run
        missing = [l for l in self.classifier.labels if l not in self.ramp.bins]
        if missing:
            raise ValueError(f"these labels have no ramp.bins angle: {missing}")
        if "unknown" not in self.ramp.bins:
            raise ValueError("ramp.bins needs an 'unknown' angle — it is the reject bin")

        for name in ("home", "tray_hover", "ramp_place"):
            if name not in self.arm.poses:
                raise ValueError(f"arm.poses.{name} is required")

        if self.bus.port == self.arm.port:
            raise ValueError(
                f"bus.port and arm.port are both {self.bus.port} — the arm has its "
                "own adapter; scripts/find_ports.sh names both"
            )

        ids = [self.bucket.servo_id, self.tray.servo_id,
               self.ramp.rotate_servo_id, self.ramp.lower_servo_id]
        if len(set(ids)) != len(ids):
            raise ValueError(f"two mechanisms share a servo id: {ids}")

        for name, roi in (("tray_roi", self.camera.tray_roi), ("ramp_roi", self.camera.ramp_roi)):
            x0, y0, x1, y1 = roi
            if not (0 <= x0 < x1 <= 1 and 0 <= y0 < y1 <= 1):
                raise ValueError(f"camera.{name} must be [x0,y0,x1,y1] fractions with x0<x1, y0<y1")

    def check_hardware(self) -> None:
        """Extra checks that only matter on the real machine."""
        import numpy as np

        if not self.camera.homography_calibrated:
            raise ValueError(
                "camera.homography has not been calibrated for this build. Run "
                "scripts/calibrate_homography.py and set "
                "camera.homography_calibrated: true, or pass --sim."
            )
        if np.allclose(np.asarray(self.camera.homography, dtype=float), np.eye(3)):
            raise ValueError("camera.homography is the identity matrix — not usable")

    def catalog_path(self) -> Path:
        """classifier.catalog, resolved against the repo root rather than the cwd."""
        p = Path(self.classifier.catalog)
        return p if p.is_absolute() else self.path.parent / p
