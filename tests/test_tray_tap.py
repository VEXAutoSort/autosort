"""scripts/tray_tap.py: each key fires the same Tray calls a real run makes."""
from __future__ import annotations

import asyncio
import importlib.util
import sys
from pathlib import Path

import pytest

from autosort.config import Config
from autosort.hardware.mechanisms import Tray
from autosort.hardware.shaker import KasaShaker

spec = importlib.util.spec_from_file_location(
    "tray_tap", Path(__file__).resolve().parent.parent / "scripts" / "tray_tap.py")
tray_tap = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tray_tap)


class FakePlug:
    def __init__(self):
        self.on = False
        self.log: list[str] = []

    async def update(self):
        pass

    async def turn_on(self):
        self.log.append("on")
        self.on = True

    async def turn_off(self):
        self.log.append("off")
        self.on = False

    async def disconnect(self):
        self.log.append("disconnect")


async def _no_sleep(_seconds):
    return None


@pytest.fixture
def tray(monkeypatch, fake_kasa):
    fake = FakePlug()

    class Discover:
        @staticmethod
        async def discover_single(host, **kwargs):
            return fake

    fake_kasa.Discover = Discover
    monkeypatch.setattr(asyncio, "sleep", _no_sleep)
    cfg = Config.load()
    t = Tray(cfg.tray, KasaShaker("10.0.0.2"))
    t.settle = lambda: None
    t.home()
    fake.log.clear()
    yield t, fake, {"stuck": 0, "give_up_after": cfg.run.max_pick_failures}
    t.stop()
    assert fake.on is False


def test_enter_is_the_stuck_pick_shake(tray):
    t, plug, state = tray
    assert tray_tap.handle("\r", t, state)
    assert plug.log.count("on") == t.cfg.nudge_pulses
    assert plug.on is False
    assert state["stuck"] == 1


def test_d_is_the_dose_shake(tray):
    t, plug, state = tray
    tray_tap.handle("d", t, state)
    assert plug.log.count("on") == t.cfg.dose_pulses
    assert plug.on is False


def test_timing_keys_change_this_session_and_respect_the_floor(tray):
    t, plug, state = tray
    on0, off0 = t.cfg.pulse_on_s, t.cfg.pulse_off_s
    tray_tap.handle("+", t, state)
    tray_tap.handle("]", t, state)
    assert t.cfg.pulse_on_s == pytest.approx(on0 + 0.1)
    assert t.cfg.pulse_off_s == pytest.approx(off0 + 0.1)
    for _ in range(20):
        tray_tap.handle("-", t, state)
    assert t.cfg.pulse_on_s == pytest.approx(tray_tap.MIN_PULSE_S)
    tray_tap.handle("n", t, state)
    tray_tap.handle("\r", t, state)
    assert plug.log.count("on") == t.cfg.nudge_pulses == 2


def test_q_quits(tray):
    t, _plug, state = tray
    assert tray_tap.handle("q", t, state) is False


def test_end_of_input_quits(tray):
    t, _plug, state = tray
    assert tray_tap.handle("", t, state) is False


def test_a_dropped_connection_is_recovered_with_the_motor_off(tray, capsys):
    t, plug, _state = tray
    plug.on = True
    assert tray_tap.recover(t, ConnectionError("wifi dropped"))
    assert plug.on is False


def test_it_says_to_pull_the_plug_when_it_cannot_switch_off(tray, capsys, monkeypatch):
    t, _plug, _state = tray

    def gone():
        raise ConnectionError("gone")

    monkeypatch.setattr(t.shaker, "off", gone)
    assert tray_tap.recover(t, ConnectionError("wifi dropped")) is False
    assert "Pull the plug" in capsys.readouterr().out
    monkeypatch.undo()


def press(keys: bytes) -> str:
    """What read_key returns for keys typed at a real terminal."""
    import os
    import pty
    import subprocess
    import time

    code = ("import importlib.util,sys;"
            f"s=importlib.util.spec_from_file_location('t',{str(spec.origin)!r});"
            "m=importlib.util.module_from_spec(s);s.loader.exec_module(m);"
            "print('ready',flush=True);print(repr(m.read_key()),flush=True)")
    master, slave = pty.openpty()
    proc = subprocess.Popen([sys.executable, "-c", code], stdin=slave,
                            stdout=subprocess.PIPE, text=True)
    try:
        assert proc.stdout.readline().strip() == "ready"
        time.sleep(0.3)
        os.write(master, keys)
        return proc.communicate(timeout=10)[0].strip()
    finally:
        proc.kill()
        os.close(master)
        os.close(slave)


def test_keys_at_a_real_terminal():
    assert press(b"\r") == repr("\r")
    assert press(b"d") == repr("d")
    assert press(b"\x1b[A") == repr("?")   # an arrow, not the "[" command
