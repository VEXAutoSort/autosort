"""The tray's pulses, against a fake smart plug: the count, and that it ends off."""
from __future__ import annotations

import asyncio
import sys
import types

import pytest

from autosort.config import Config
from autosort.hardware.mechanisms import Tray
from autosort.hardware.shaker import KasaShaker


class FakePlug:
    def __init__(self, fail_on: int | None = None):
        self.on = False
        self.log: list[str] = []
        self.fail_on = fail_on

    async def update(self):
        pass

    async def turn_on(self):
        self.log.append("on")
        self.on = True
        if self.fail_on is not None and self.log.count("on") == self.fail_on:
            raise ConnectionError("wifi dropped")

    async def turn_off(self):
        self.log.append("off")
        self.on = False

    async def disconnect(self):
        self.log.append("disconnect")


@pytest.fixture
def plug(monkeypatch):
    """Stand in for python-kasa so no plug or network is needed."""
    fake = FakePlug()

    class Discover:
        @staticmethod
        async def discover_single(host, **kwargs):
            return fake

    monkeypatch.setitem(sys.modules, "kasa", types.SimpleNamespace(Discover=Discover))
    monkeypatch.setattr(asyncio, "sleep", _no_sleep)
    return fake


async def _no_sleep(_seconds):
    return None


def test_opening_switches_the_motor_off(plug):
    plug.on = True                       # left on by a crashed run
    shaker = KasaShaker("10.0.0.2")
    shaker.open()
    assert plug.on is False
    shaker.close()


def test_a_dose_is_n_pulses_and_ends_off(plug):
    cfg = Config.load().tray
    tray = Tray(cfg, KasaShaker("10.0.0.2"))
    tray.home()
    plug.log.clear()

    tray.vibrate()
    assert plug.log.count("on") == cfg.dose_pulses
    assert plug.on is False

    plug.log.clear()
    tray.nudge()
    assert plug.log.count("on") == cfg.nudge_pulses
    assert plug.on is False
    tray.stop()
    assert "disconnect" in plug.log


def test_a_failure_mid_pulse_still_leaves_the_motor_off(plug):
    plug.fail_on = 2
    shaker = KasaShaker("10.0.0.2")
    shaker.open()
    with pytest.raises(ConnectionError):
        shaker.pulses(3, 0.5, 0.5)
    assert plug.on is False
    shaker.close()


def test_the_machine_stops_the_shaker_first(plug):
    """Shutting down must not leave the motor running, even if the arm errors."""
    from autosort.cycle import Machine
    from autosort.hardware.sim import build

    cfg = Config.load()
    _world, parts = build(cfg, pieces=1, fast=True)
    order = []
    parts["tray"].stop = lambda: order.append("tray")
    parts["arm"].home = lambda: order.append("arm")
    Machine(cfg, **parts).stop()
    assert order[0] == "tray"


def test_ctrl_c_mid_pulse_cannot_switch_the_motor_back_on(plug, monkeypatch):
    """A real Ctrl-C lands while the event loop is waiting, which leaves the pulse
    train pending with the motor ON. Switching off must cancel it, or it resumes
    the next time the loop runs and turns the motor on again."""
    shaker = KasaShaker("10.0.0.2")
    shaker.open()

    loop = shaker._loop
    gate = loop.create_future()          # stands in for the on_s sleep still running
    calls = []

    async def sleep(_seconds):
        calls.append(_seconds)
        if len(calls) == 1:
            await gate

    monkeypatch.setattr(asyncio, "sleep", sleep)
    loop.create_task(shaker._pulses(3, 0.5, 0.5))
    for _ in range(3):                       # a few loop ticks, then "interrupted"
        loop.call_soon(loop.stop)
        loop.run_forever()
    assert plug.on is True                   # stuck mid-pulse
    gate.set_result(None)                    # the sleep finishes while we shut down

    shaker.close()
    assert plug.on is False
    assert plug.log.count("on") == 1
