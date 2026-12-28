"""The arm driver against a fake lerobot, so the wiring is checked without an arm."""
from __future__ import annotations

import sys
import types

import pytest

from autosort.config import Config
from autosort.hardware import arm as arm_mod
from autosort.kinematics import ArmModel
from autosort.vision.locate import GraspPose


class FakeBus:
    def __init__(self, robot):
        self.robot = robot
        self.torque = True

    def disable_torque(self, motors=None):
        self.torque = False

    def enable_torque(self, motors=None):
        self.torque = True

    def sync_write(self, name, values):
        self.robot.goal_writes.append(dict(values))


class FakeSO101:
    last = None

    def __init__(self, cfg):
        self.cfg = cfg
        self.pos = {j: 0.0 for j in arm_mod.JOINTS + ("gripper",)}
        self.actions: list[dict] = []
        self.goal_writes: list[dict] = []
        self.bus = FakeBus(self)
        self.gripper_stops_at = 0.0
        FakeSO101.last = self

    def connect(self):
        pass

    def disconnect(self):
        pass

    def get_observation(self):
        return {f"{k}.pos": v for k, v in self.pos.items()}

    def send_action(self, action):
        self.actions.append(dict(action))
        for k, v in action.items():
            name = k.removesuffix(".pos")
            self.pos[name] = max(v, self.gripper_stops_at) if name == "gripper" else v
        return action


class FakeConfig:
    def __init__(self, **kw):
        self.__dict__.update(kw)


@pytest.fixture
def arm(monkeypatch):
    mod = types.SimpleNamespace(SO101Follower=FakeSO101, SO101FollowerConfig=FakeConfig)
    monkeypatch.setitem(sys.modules, "lerobot", types.ModuleType("lerobot"))
    monkeypatch.setitem(sys.modules, "lerobot.robots", types.ModuleType("lerobot.robots"))
    monkeypatch.setitem(sys.modules, "lerobot.robots.so_follower", mod)
    monkeypatch.setattr(arm_mod.time, "sleep", lambda s: None)
    cfg = Config.load()
    a = arm_mod.Arm(cfg.arm)
    a.connect()
    return a


def test_connects_in_degrees_with_a_step_limit_that_spares_the_gripper(arm):
    cfg = FakeSO101.last.cfg
    assert cfg.use_degrees is True
    assert cfg.max_relative_target["gripper"] == 100.0
    assert cfg.max_relative_target["elbow_flex"] == arm.cfg.max_step_deg


def test_a_pick_descends_onto_the_ik_solution_and_lifts(arm):
    robot = FakeSO101.last
    robot.gripper_stops_at = 12.0              # closes on a piece
    g = GraspPose(x=150.0, y=20.0, theta=0.3, width_mm=6.0)

    assert arm.pick(g) is True

    ik = arm.cfg.ik
    model = ArmModel.from_cfg(ik)
    above, down, _ = model.solve_pick(g.x, g.y, ik["grasp_z"], ik["grasp_z"] + ik["approach_clearance"], g.theta)
    joint_moves = [a for a in robot.actions if "elbow_flex.pos" in a]
    reached = [m for m in joint_moves if m["elbow_flex.pos"] == pytest.approx(down["elbow_flex"])]
    assert reached, "never reached the grasp"
    assert joint_moves[-1]["shoulder_lift.pos"] == pytest.approx(above["shoulder_lift"])
    # no single interpolation step is a big jump
    for a, b in zip(joint_moves, joint_moves[1:]):
        assert abs(a["shoulder_lift.pos"] - b["shoulder_lift.pos"]) <= arm.cfg.max_step_deg


def test_an_empty_gripper_is_a_failed_pick(arm):
    FakeSO101.last.gripper_stops_at = 0.0
    assert arm.pick(GraspPose(150.0, 0.0, 0.0, 6.0)) is False


def test_an_unreachable_piece_fails_without_moving(arm):
    robot = FakeSO101.last
    assert arm.pick(GraspPose(900.0, 0.0, 0.0, 6.0)) is False
    assert robot.actions == []


def test_torque_comes_back_where_the_arm_is_not_where_it_was(arm):
    robot = FakeSO101.last
    arm.torque(False)
    robot.pos["elbow_flex"] = 42.0              # moved by hand while limp
    arm.torque(True)
    assert robot.goal_writes[-1]["elbow_flex"] == 42.0
    assert robot.bus.torque is True
