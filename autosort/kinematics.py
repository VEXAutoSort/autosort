"""SO-101 kinematics for top-down picking, and the fit that calibrates it.

Pure maths, no hardware, so all of it is tested in tests/test_kinematics.py.

Frames
------
Arm frame, millimetres: origin under the pan axis, +x straight out in front of
the arm, +y to its left, +z up, with z = 0 on the tray floor. Angles in this
module are geometric: a link's angle is measured from horizontal, up positive.

The vertical plane through the target holds the shoulder, elbow and wrist:

    shoulder pivot  at (shoulder_x, base_height)       radial, height
    elbow           shoulder + link_1 at angle a1
    wrist pivot     elbow    + link_2 at angle a1 + a2
    gripper tip     wrist    + tool_len at angle a1 + a2 + a3

Top-down picking holds the tool vertical: a1 + a2 + a3 = -90 degrees.

Servos
------
lerobot reports each joint in degrees from wherever its middle was at
calibration time, and which way is positive depends on how the horn went on. So
every joint gets a sign and an offset:

    servo_deg = sign * geometric_deg + offset

Nobody measures those by hand. `scripts/calibrate_ik.py` has you touch the
gripper tip to the same tray marks the camera homography uses, and `fit()` finds
the signs, offsets, shoulder height and shoulder setback that explain what the
servos read there. Because the camera and the arm are calibrated against the same
marks, a ruler error in where a mark is cancels out instead of adding up.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field, replace

PLANAR = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")


class Unreachable(ValueError):
    """The arm cannot put the gripper there with the tool pointing straight down."""


@dataclass
class ArmModel:
    link_1: float = 116.0          # shoulder pivot to elbow pivot, mm
    link_2: float = 135.0          # elbow pivot to wrist pivot, mm
    tool_len: float = 105.0        # wrist pivot to gripper tip (jaws closed), mm
    base_height: float = 120.0     # shoulder pivot above the tray floor, mm
    shoulder_x: float = 0.0        # shoulder pivot ahead of the pan axis, mm
    # Rise of the tray floor per mm of +y, seen from the arm. The tray is shimmed
    # level on a table that sags, so the two are not quite parallel. Every z here is
    # height above the floor, so only fk and ik need to know. A tilt along x needs no
    # number of its own: the shoulder_lift offset takes it up.
    side_tilt: float = 0.0
    # Tool angles to try, steepest first. Straight down (-90) is the clean grasp;
    # tilting up to 20 degrees adds about 35 mm of reach for the far corners.
    pitches: tuple[float, ...] = (-90.0, -80.0, -70.0)
    signs: dict[str, float] = field(default_factory=lambda: {j: 1.0 for j in PLANAR + ("wrist_roll",)})
    offsets: dict[str, float] = field(default_factory=lambda: {j: 0.0 for j in PLANAR + ("wrist_roll",)})

    @staticmethod
    def from_cfg(ik: dict) -> "ArmModel":
        m = ArmModel()
        for name in ("link_1", "link_2", "tool_len", "base_height", "shoulder_x", "side_tilt"):
            if name in ik:
                setattr(m, name, float(ik[name]))
        if "pitches" in ik:
            m.pitches = tuple(float(p) for p in ik["pitches"])
        m.signs = {**m.signs, **{k: float(v) for k, v in (ik.get("signs") or {}).items()}}
        m.offsets = {**m.offsets, **{k: float(v) for k, v in (ik.get("offsets") or {}).items()}}
        return m

    # --- geometric <-> servo --------------------------------------------------
    def to_servo(self, geometric: dict[str, float]) -> dict[str, float]:
        return {j: self.signs[j] * v + self.offsets[j] for j, v in geometric.items()}

    def to_geometric(self, servo: dict[str, float]) -> dict[str, float]:
        return {j: (v - self.offsets[j]) * self.signs[j] for j, v in servo.items()
                if j in self.signs}

    # --- forward ----------------------------------------------------------------
    def fk_geometric(self, g: dict[str, float]) -> tuple[float, float, float]:
        """Gripper tip (x, y, z) in mm from geometric joint angles in degrees."""
        pan = math.radians(g["shoulder_pan"])
        a1 = math.radians(g["shoulder_lift"])
        a12 = a1 + math.radians(g["elbow_flex"])
        a123 = a12 + math.radians(g["wrist_flex"])
        r = (self.shoulder_x + self.link_1 * math.cos(a1) + self.link_2 * math.cos(a12)
             + self.tool_len * math.cos(a123))
        z = (self.base_height + self.link_1 * math.sin(a1) + self.link_2 * math.sin(a12)
             + self.tool_len * math.sin(a123))
        y = r * math.sin(pan)
        return r * math.cos(pan), y, z - self.side_tilt * y

    def fk(self, servo: dict[str, float]) -> tuple[float, float, float]:
        """Gripper tip (x, y, z) in mm from servo readings in degrees."""
        return self.fk_geometric(self.to_geometric(servo))

    # --- inverse ----------------------------------------------------------------
    def ik_geometric(self, x: float, y: float, z: float, yaw: float = 0.0,
                     pitch_deg: float = -90.0) -> dict[str, float]:
        """Geometric angles that put the tip at (x, y, z), tool straight down.

        `yaw` is the direction the jaws should close along, radians in the arm
        frame. The jaws are symmetric, so it is folded into +-90 degrees of the
        arm's radial direction to keep the wrist roll short. `pitch_deg` is the
        tool's angle from horizontal; -90 is straight down and is what picking uses.
        """
        l1, l2 = self.link_1, self.link_2
        pitch = math.radians(pitch_deg)
        pan = math.atan2(y, x)
        # back off from the tip along the tool to find the wrist pivot
        reach = math.hypot(x, y) - self.shoulder_x - self.tool_len * math.cos(pitch)
        rise = z + self.side_tilt * y - self.base_height - self.tool_len * math.sin(pitch)

        dist = math.hypot(reach, rise)
        if dist > l1 + l2 - 1e-6 or dist < abs(l1 - l2) + 1e-6 or reach <= 0:
            raise Unreachable(f"({x:.0f}, {y:.0f}, {z:.0f}) mm is out of reach top-down")

        cos_elbow = (dist ** 2 - l1 ** 2 - l2 ** 2) / (2 * l1 * l2)
        a2 = -math.acos(max(-1.0, min(1.0, cos_elbow)))   # elbow up: forearm bends down
        a1 = math.atan2(rise, reach) - math.atan2(l2 * math.sin(a2), l1 + l2 * math.cos(a2))
        a3 = pitch - a1 - a2

        return {
            "shoulder_pan": math.degrees(pan),
            "shoulder_lift": math.degrees(a1),
            "elbow_flex": math.degrees(a2),
            "wrist_flex": math.degrees(a3),
            "wrist_roll": fold_90(math.degrees(yaw - pan)),
        }

    def ik(self, x: float, y: float, z: float, yaw: float = 0.0,
           pitch_deg: float = -90.0) -> dict[str, float]:
        """Servo angles, in lerobot degrees, for a grasp at (x, y, z)."""
        return self.to_servo(self.ik_geometric(x, y, z, yaw, pitch_deg))

    def solve_pick(self, x: float, y: float, z_down: float, z_above: float,
                   yaw: float = 0.0) -> tuple[dict[str, float], dict[str, float], float]:
        """Servo angles above the piece and at it, at the steepest tool angle in
        `pitches` that reaches both, so the descent is a straight drop.
        Returns (above, down, pitch_deg)."""
        for pitch in self.pitches:
            try:
                above = self.ik(x, y, z_above, yaw, pitch)
                down = self.ik(x, y, z_down, yaw, pitch)
                return above, down, pitch
            except Unreachable:
                continue
        raise Unreachable(f"({x:.0f}, {y:.0f}) mm is out of reach at every tool angle "
                          f"in {list(self.pitches)}")

    def reachable(self, x: float, y: float, z_down: float, z_above: float | None = None) -> bool:
        try:
            self.solve_pick(x, y, z_down, z_down if z_above is None else z_above)
            return True
        except Unreachable:
            return False


def fold_90(deg: float) -> float:
    """An angle for symmetric jaws: the same grasp as deg, within [-90, 90)."""
    return (deg + 90.0) % 180.0 - 90.0


# --- calibration fit ------------------------------------------------------------

@dataclass
class FitResult:
    model: ArmModel
    residuals_mm: list[float]

    @property
    def rms_mm(self) -> float:
        return math.sqrt(sum(r * r for r in self.residuals_mm) / len(self.residuals_mm))

    @property
    def worst_mm(self) -> float:
        return max(self.residuals_mm)


def fit(samples: list[tuple[dict[str, float], tuple[float, float, float]]],
        start: ArmModel) -> FitResult:
    """Find the signs, offsets, base_height, shoulder_x and side_tilt that best
    explain samples.

    Each sample is (servo degrees read off the arm, where the tip really was in
    mm). Link lengths stay at what was measured with a ruler. Every combination of
    joint signs is tried and the best least-squares fit wins, so a horn mounted
    the other way round is found rather than assumed.
    """
    import numpy as np

    if len(samples) < 4:
        raise ValueError("need at least 4 taught points to fit 7 numbers")

    best: FitResult | None = None
    for combo in itertools.product((1.0, -1.0), repeat=len(PLANAR)):
        signs = {**start.signs, **dict(zip(PLANAR, combo))}
        model = replace(start, signs=signs, offsets=dict(start.offsets))
        model.offsets.update(_seed_offsets(model, samples))
        p0 = np.array([model.offsets[j] for j in PLANAR] + [model.base_height, model.shoulder_x,
                                                               model.side_tilt])
        p = _levenberg_marquardt(lambda q: _residual_vector(q, model, samples), p0)
        fitted = _settle_turns(_apply(p, model), samples)
        if not _right_way_up(fitted, samples):
            continue
        res = [math.dist(fitted.fk(servo), target) for servo, target in samples]
        result = FitResult(fitted, res)
        if best is None or result.rms_mm < best.rms_mm:
            best = result
    if best is None:
        raise ValueError("no arrangement of joint signs puts the arm above the tray and "
                         "reaching down to these marks; re-teach them")
    return best


def _right_way_up(model: ArmModel, samples) -> bool:
    """Whether this fit is an arm that stands above the tray and reaches down.

    Every mark lies on the tray floor, so the arm's mirror image, hanging below
    the tray and reaching up, explains the same readings exactly as well. So does
    one facing backwards. Noise alone would pick between them, and the wrong one
    drives the gripper into the tray when asked to lift. Only the real one agrees
    with the IK the picks use: elbow up, reaching forward, tool pointing down.
    """
    if model.base_height <= 0:
        return False
    for servo, _ in samples:
        g = model.to_geometric(servo)
        pitch = g["shoulder_lift"] + g["elbow_flex"] + g["wrist_flex"]
        if math.sin(math.radians(pitch)) >= 0:
            return False
        try:
            back = model.ik(*model.fk(servo), 0.0, pitch)
        except Unreachable:
            return False
        if any(abs(_wrap(back[j] - servo[j])) > 1.0 for j in PLANAR):
            return False
    return True


def _settle_turns(model: ArmModel, samples) -> ArmModel:
    """Shift offsets by whole turns so the IK's answers land where the servos read,
    not 360 degrees away from it. The gripper ends up in the same place either way,
    but a servo cannot go there."""
    offsets = dict(model.offsets)
    for j in PLANAR:
        turns = []
        for servo, _ in samples:
            g = model.to_geometric(servo)
            pitch = g["shoulder_lift"] + g["elbow_flex"] + g["wrist_flex"]
            try:
                back = model.ik(*model.fk(servo), 0.0, pitch)
            except Unreachable:
                continue
            turns.append(round((servo[j] - back[j]) / 360.0))
        if turns:
            offsets[j] += 360.0 * sorted(turns)[len(turns) // 2]
    return replace(model, offsets=offsets)


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _apply(p, model: ArmModel) -> ArmModel:
    offsets = {**model.offsets, **{j: float(v) for j, v in zip(PLANAR, p[:4])}}
    return replace(model, offsets=offsets, base_height=float(p[4]), shoulder_x=float(p[5]),
                   side_tilt=float(p[6]))


def _residual_vector(p, model: ArmModel, samples):
    import numpy as np

    m = _apply(p, model)
    out = []
    for servo, target in samples:
        out.extend(np.subtract(m.fk(servo), target))
    return np.array(out)


def _seed_offsets(model: ArmModel, samples) -> dict[str, float]:
    """A starting guess: what the offsets would be if every taught pose had the
    tool exactly vertical. The fit then drops that assumption."""
    sums = {j: [0.0, 0.0] for j in PLANAR}
    for servo, (x, y, z) in samples:
        try:
            g = model.ik_geometric(x, y, z)
        except Unreachable:
            continue
        for j in PLANAR:
            o = math.radians(servo[j] - model.signs[j] * g[j])
            sums[j][0] += math.cos(o)
            sums[j][1] += math.sin(o)
    return {j: math.degrees(math.atan2(s, c)) for j, (c, s) in sums.items() if c or s}


def _levenberg_marquardt(residual, p0, iterations: int = 200):
    import numpy as np

    p = np.asarray(p0, dtype=float)
    lam = 1e-2
    r = residual(p)
    cost = float(r @ r)
    for _ in range(iterations):
        jac = np.empty((r.size, p.size))
        for i in range(p.size):
            step = np.zeros_like(p)
            step[i] = 1e-4
            jac[:, i] = (residual(p + step) - r) / 1e-4
        jtj = jac.T @ jac
        grad = jac.T @ r
        while True:
            try:
                delta = np.linalg.solve(jtj + lam * np.diag(np.diag(jtj) + 1e-9), -grad)
            except np.linalg.LinAlgError:
                lam *= 10
                if lam > 1e8:
                    return p
                continue
            candidate = p + delta
            r_new = residual(candidate)
            cost_new = float(r_new @ r_new)
            if cost_new < cost:
                p, r, cost = candidate, r_new, cost_new
                lam = max(lam / 3, 1e-9)
                break
            lam *= 4
            if lam > 1e8:
                return p
        if float(np.abs(delta).max()) < 1e-7:
            break
    return p
