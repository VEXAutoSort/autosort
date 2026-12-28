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
    settle_s: float
    driver: str = "kasa"               # kasa: smart-plug motor (as built) | servo
    kasa_host: str = ""
    pulse_on_s: float = 0.6
    pulse_off_s: float = 0.8
    dose_pulses: int = 3
    nudge_pulses: int = 1
    center_mm: list[float] = field(default_factory=lambda: [205.0, 0.0])
    floor_mm: float = 138.0            # flat floor, inside the cove
    inner_mm: float = 154.0            # wall to wall
    servo_id: int = 10                 # servo driver only
    shake_deg: float = 6.0
    shake_hz: float = 12.0


@dataclass
class ArmCfg:
    port: str
    id: str
    pick_timeout_s: float
    gripper_empty_pos: float
    poses: dict[str, dict[str, float]]
    ik: dict[str, Any]
    timing: dict[str, float]
    gripper_open: float = 70.0         # gripper % while approaching a piece
    jaw_open_mm: float = 34.0          # jaw tip to jaw tip at gripper_open
    finger_mm: float = 6.0             # one jaw's thickness, for wall clearance
    max_step_deg: float = 10.0         # lerobot clips any joint step bigger than this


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

        if self.tray.driver not in ("kasa", "servo"):
            raise ValueError(f"tray.driver must be kasa or servo, not {self.tray.driver!r}")
        if self.tray.driver == "kasa" and not self.tray.kasa_host:
            raise ValueError("tray.kasa_host is empty — `kasa discover` prints the plug's address")
        if self.tray.driver == "kasa" and self.tray.pulse_on_s < 0.3:
            raise ValueError(
                f"tray.pulse_on_s {self.tray.pulse_on_s}s is shorter than the smart plug "
                "can switch reliably; use 0.3 s or more")
        if self.tray.dose_pulses < 1 or self.tray.nudge_pulses < 1:
            raise ValueError("tray.dose_pulses and tray.nudge_pulses must be at least 1")

        for key in ("grasp_z", "approach_clearance"):
            if key not in self.arm.ik:
                raise ValueError(f"arm.ik.{key} is required")
        if self.arm.ik["grasp_z"] + self.arm.ik["approach_clearance"] < 30:
            raise ValueError("arm.ik.approach_clearance must lift the gripper above the "
                             "tray wall (24 mm) before it moves sideways")

        ids = [self.bucket.servo_id, self.ramp.rotate_servo_id, self.ramp.lower_servo_id]
        if self.tray.driver == "servo":
            ids.append(self.tray.servo_id)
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
        if not self.arm.ik.get("calibrated", False):
            raise ValueError(
                "arm.ik has not been fitted to this arm and tray. Run "
                "scripts/calibrate_ik.py (it sets arm.ik.calibrated: true), or pass --sim.")

    def catalog_path(self) -> Path:
        """classifier.catalog, resolved against the repo root rather than the cwd."""
        p = Path(self.classifier.catalog)
        return p if p.is_absolute() else self.path.parent / p
