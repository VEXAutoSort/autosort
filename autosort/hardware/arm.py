"""The SO-101 arm: pick one piece off the tray, set it on the ramp.

The grasp comes from the overhead camera (`autosort/vision/locate.py`) as a point
in the arm's frame plus a jaw angle. `autosort/kinematics.py` turns that into
joint angles with the tool pointing straight down, using the signs and offsets
`scripts/calibrate_ik.py` fitted on this arm and this tray.

The arm is driven through lerobot's SO-101 follower, in degrees
(`use_degrees=True`), with the calibration file lerobot saved for `arm.id`.
"""
from __future__ import annotations

import logging
import time

from ..config import ArmCfg
from ..kinematics import ArmModel, Unreachable

log = logging.getLogger("autosort.hardware")

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
STEP_HZ = 30        # waypoints are interpolated at this rate rather than sent as one jump


def make_robot(port: str, robot_id: str, max_step_deg: float | None):
    """lerobot's SO-101 follower. `lerobot.robots.so_follower` is the module from
    0.4.4 through 0.7; `so101_follower` is the older name."""
    try:
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
    except ImportError:
        from lerobot.robots.so101_follower import SO101Follower, SO101FollowerConfig

    # The gripper is exempt: it has to snap shut in one command.
    limit = None if not max_step_deg else {**{j: max_step_deg for j in JOINTS}, "gripper": 100.0}
    cfg = SO101FollowerConfig(port=port, id=robot_id, use_degrees=True,
                              max_relative_target=limit)
    return SO101Follower(cfg)


class Arm:
    def __init__(self, cfg: ArmCfg):
        self.cfg = cfg
        self.model = ArmModel.from_cfg(cfg.ik)
        self._robot = None

    # --- connection ---------------------------------------------------------
    def connect(self) -> None:
        self._robot = make_robot(self.cfg.port, self.cfg.id, self.cfg.max_step_deg)
        self._robot.connect()
        log.info("arm connected on %s", self.cfg.port)

    def disconnect(self) -> None:
        if self._robot is not None:
            self._robot.disconnect()
            self._robot = None

    # --- motion -------------------------------------------------------------
    def home(self) -> None:
        self.move_to("home")

    def move_to(self, pose_name: str, hold_gripper: bool = False) -> None:
        pose = dict(self.cfg.poses[pose_name])
        if hold_gripper:
            pose.pop("gripper", None)
        self._send(pose)

    def pick(self, grasp) -> bool:
        """Descend onto `grasp`, close, lift. False if it could not or came up empty.

        `grasp` is a GraspPose: a point in the arm's frame in mm, plus the angle
        the jaws should close along.
        """
        ik = self.cfg.ik
        z_grasp = ik["grasp_z"]
        z_above = z_grasp + ik["approach_clearance"]
        try:
            above, down, pitch = self.model.solve_pick(grasp.x, grasp.y, z_grasp, z_above,
                                                       grasp.theta)
        except Unreachable as exc:
            log.info("arm: %s", exc)
            return False
        if pitch != -90.0:
            log.info("arm: far piece, tool tilted to %.0f deg", pitch)

        deadline = time.monotonic() + self.cfg.pick_timeout_s
        self._open_gripper()
        self._send(above)
        self._send(down)
        self._close_gripper()
        self._send(above, hold_gripper=True)

        if time.monotonic() > deadline:
            log.warning("pick took longer than arm.pick_timeout_s (%.0fs) — "
                        "check the arm's power and cable", self.cfg.pick_timeout_s)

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
    def joints(self) -> dict[str, float]:
        """Every joint's present position, lerobot degrees (gripper 0-100)."""
        obs = self._robot.get_observation()
        return {k.removesuffix(".pos"): float(v) for k, v in obs.items() if k.endswith(".pos")}

    def gripper_pos(self) -> float:
        return self.joints()["gripper"]

    def holding(self) -> bool:
        """A gripper that closed on a piece stops short of fully closed."""
        return self.gripper_pos() > self.cfg.gripper_empty_pos

    def torque(self, on: bool, motors: list[str] | None = None) -> None:
        """Free the joints so the arm can be posed by hand (calibration, teaching).

        Before torque comes back, each goal is set to where the joint is now.
        Otherwise the servo still holds the goal from before it went limp and
        snaps back to it the moment it is powered.
        """
        bus = self._robot.bus
        if not on:
            bus.disable_torque(motors)
            return
        here = self.joints()
        names = motors or list(here)
        bus.sync_write("Goal_Position", {m: here[m] for m in names})
        bus.enable_torque(motors)

    # --- plumbing -----------------------------------------------------------
    def _send(self, goal: dict[str, float], hold_gripper: bool = False) -> None:
        """Glide to a waypoint over `timing.move_s`, then wait for it.

        The path is interpolated from where the joints are now, so no servo is
        ever asked to jump the whole way at full speed, and lerobot's
        `max_relative_target` (arm.max_step_deg) clips any single step that would.
        """
        goal = dict(goal)
        if hold_gripper:
            goal.pop("gripper", None)
        start = self.joints()
        steps = max(1, int(self.cfg.timing["move_s"] * STEP_HZ * 0.8))
        for i in range(1, steps + 1):
            s = i / steps
            s = s * s * (3 - 2 * s)                     # ease in and out
            self._robot.send_action({f"{j}.pos": start[j] + (v - start[j]) * s
                                     for j, v in goal.items()})
            time.sleep(1.0 / STEP_HZ)
        time.sleep(self.cfg.timing["move_s"] * 0.2)     # let the servos catch up

    def _open_gripper(self) -> None:
        self._robot.send_action({"gripper.pos": self.cfg.gripper_open})
        time.sleep(self.cfg.timing["grip_s"])

    def _close_gripper(self) -> None:
        self._robot.send_action({"gripper.pos": 0.0})
        time.sleep(self.cfg.timing["grip_s"])
