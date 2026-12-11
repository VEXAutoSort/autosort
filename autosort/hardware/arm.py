"""The SO-101 arm: pick one piece off the tray, set it on the ramp.

The grasp comes from the overhead camera (`autosort/vision/locate.py`), so the
arm only has to execute a pose it is handed.
"""
from __future__ import annotations

import logging
import math
import time

from ..config import ArmCfg

log = logging.getLogger("autosort.hardware")

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")


class Arm:
    def __init__(self, cfg: ArmCfg):
        self.cfg = cfg
        self._bus = None

    # --- connection ---------------------------------------------------------
    def connect(self) -> None:
        from lerobot.common.robot_devices.motors.feetech import FeetechMotorsBus

        self._bus = FeetechMotorsBus(port=self.cfg.port, motors=_motor_table())
        self._bus.connect()
        log.info("arm connected on %s", self.cfg.port)

    def disconnect(self) -> None:
        if self._bus is not None:
            self._bus.disconnect()
            self._bus = None

    # --- motion -------------------------------------------------------------
    def home(self) -> None:
        self.move_to("home")

    def move_to(self, pose_name: str, hold_gripper: bool = False) -> None:
        pose = dict(self.cfg.poses[pose_name])
        if hold_gripper:
            pose.pop("gripper", None)
        self._send(pose)

    def pick(self, grasp) -> bool:
        """Descend onto `grasp`, close, lift. False if the gripper came up empty.

        `grasp` is a GraspPose: a point in the arm's frame in mm, plus the yaw
        that closes the jaws across the piece.
        """
        ik = self.cfg.ik
        above = ik["surface_z"] + ik["approach_clearance"]
        deadline = time.monotonic() + self.cfg.pick_timeout_s

        self._open_gripper()
        self._send(self._solve(grasp.x, grasp.y, above, grasp.theta))
        self._send(self._solve(grasp.x, grasp.y, ik["surface_z"], grasp.theta))
        self._close_gripper()
        self._send(self._solve(grasp.x, grasp.y, above, grasp.theta))

        # A write to a dead port blocks; without this the run loop hangs forever
        # with the gripper closed somewhere over the tray.
        if time.monotonic() > deadline:
            raise TimeoutError(
                f"pick took longer than arm.pick_timeout_s ({self.cfg.pick_timeout_s}s)"
            )

        if not self.holding():
            log.info("arm: gripper closed on nothing")
            return False
        return True

    def place_on_ramp(self) -> None:
        """Carry the held piece to the ramp and let go."""
        self.move_to("ramp_place", hold_gripper=True)
        self._open_gripper()
        self.move_to("tray_hover")

    def drop_back(self) -> None:
        """Return a piece to the tray — used when a pick grabbed more than one."""
        self.move_to("tray_hover", hold_gripper=True)
        self._open_gripper()

    # --- feedback -----------------------------------------------------------
    def gripper_pos(self) -> float:
        return float(self._bus.read("Present_Position", "gripper")[0])

    def holding(self) -> bool:
        """A gripper that closed on a piece stops short of fully closed."""
        return self.gripper_pos() > self.cfg.gripper_empty_pos

    # --- inverse kinematics -------------------------------------------------
    def _solve(self, x: float, y: float, z: float, theta: float) -> dict[str, float]:
        """Top-down IK: reach (x, y, z) in mm from the arm's base.

        Two-link solve in the vertical plane through the target, wrist held level
        so the gripper points straight down.
        """
        ik = self.cfg.ik
        l1, l2 = ik["link_1"], ik["link_2"]

        pan = math.degrees(math.atan2(y, x))
        reach = math.hypot(x, y) - ik["tool_len"]
        rise = z - ik["base_height"]

        dist = math.hypot(reach, rise)
        if dist > l1 + l2:
            raise ValueError(f"grasp at ({x:.0f}, {y:.0f}, {z:.0f}) mm is out of reach")

        cos_elbow = (dist**2 - l1**2 - l2**2) / (2 * l1 * l2)
        elbow = math.acos(max(-1.0, min(1.0, cos_elbow)))
        shoulder = math.atan2(rise, reach) - math.atan2(
            l2 * math.sin(elbow), l1 + l2 * math.cos(elbow)
        )

        return {
            "shoulder_pan": pan,
            "shoulder_lift": math.degrees(shoulder),
            "elbow_flex": math.degrees(elbow),
            "wrist_flex": -(math.degrees(shoulder) + math.degrees(elbow)),
            "wrist_roll": math.degrees(theta),
        }

    # --- plumbing -----------------------------------------------------------
    def _send(self, joints: dict[str, float]) -> None:
        """Send one waypoint and wait for it. Open loop: the servos report
        position but not whether they have settled, so the wait is a constant."""
        for name, value in joints.items():
            self._bus.write("Goal_Position", value, name)
        time.sleep(self.cfg.timing["move_s"])

    def _open_gripper(self) -> None:
        self._bus.write("Goal_Position", 70.0, "gripper")
        time.sleep(self.cfg.timing["grip_s"])

    def _close_gripper(self) -> None:
        self._bus.write("Goal_Position", 0.0, "gripper")
        time.sleep(self.cfg.timing["grip_s"])


def _motor_table() -> dict[str, tuple[int, str]]:
    return {name: (i + 1, "sts3215") for i, name in enumerate(JOINTS + ("gripper",))}
