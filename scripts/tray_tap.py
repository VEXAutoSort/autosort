"""Shake the real tray by hand, one key press at a time.

Each key fires exactly what a real run does, through the same Tray code and
config.yaml timings, so what you see on the tray is what the sorter will do:

    Enter / space   the stuck-pick shake: the arm missed, or pieces are stacked
                    and nothing is clear to grab. tray.nudge() + settle
                    (tray.nudge_pulses x tray.pulse_on_s).
    d               the shake after a dose drops in: tray.vibrate() + settle
                    (tray.dose_pulses pulses).
    + / -           pulse on-time up / down 0.1 s (not below 0.3 s)
    ] / [           pause between pulses up / down 0.1 s
    n               one more / fewer pulse per stuck-pick shake (cycles 1-3)
    o               motor off now
    q               quit (the motor is always left off)
    Ctrl-C          stop at once, even in the middle of a shake

Changes made with + - ] [ n last for this session only. When a setting works,
copy the printed values into config.yaml under tray:.

The first time, it asks for your Kasa app login and which plug is the tray's, then
remembers both (autosort/hardware/kasa_login.py). `--login` does that again.

    python scripts/tray_tap.py
    python scripts/tray_tap.py --login
"""
from __future__ import annotations

import argparse
import asyncio
import logging
import os
import sys
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from autosort.config import Config  # noqa: E402
from autosort.hardware.mechanisms import Tray  # noqa: E402
from autosort.hardware import kasa_login  # noqa: E402
from autosort.hardware.kasa_login import LoginNeeded, ShakerError  # noqa: E402
from autosort.hardware.shaker import MIN_PULSE_S, KasaShaker  # noqa: E402

STEP_S = 0.1


def settings(cfg) -> str:
    return (f"pulse_on_s: {cfg.pulse_on_s:.1f}   pulse_off_s: {cfg.pulse_off_s:.1f}   "
            f"nudge_pulses: {cfg.nudge_pulses}   dose_pulses: {cfg.dose_pulses}")


def handle(key: str, tray: Tray, state: dict) -> bool:
    """Act on one key. Returns False when it is time to quit."""
    cfg = tray.cfg
    key = key.lower()
    if key in ("", "q", "\x03", "\x04"):         # end of input, q, Ctrl-C, Ctrl-D
        return False
    if key in ("\r", "\n", " "):
        state["stuck"] += 1
        print(f"stuck-pick shake #{state['stuck']}: "
              f"{cfg.nudge_pulses} x {cfg.pulse_on_s:.1f}s")
        tray.nudge()
        tray.settle()
        if state["stuck"] == state["give_up_after"]:
            print(f"  (a real run gives up after {state['give_up_after']} failed picks in a row)")
    elif key == "d":
        print(f"dose shake: {cfg.dose_pulses} x {cfg.pulse_on_s:.1f}s, "
              f"{cfg.pulse_off_s:.1f}s apart")
        tray.vibrate()
        tray.settle()
        state["stuck"] = 0
    elif key in "+=-_][n":
        if key in "+=":
            cfg = replace(cfg, pulse_on_s=round(cfg.pulse_on_s + STEP_S, 2))
        elif key in "-_":
            cfg = replace(cfg, pulse_on_s=round(max(MIN_PULSE_S, cfg.pulse_on_s - STEP_S), 2))
        elif key == "]":
            cfg = replace(cfg, pulse_off_s=round(cfg.pulse_off_s + STEP_S, 2))
        elif key == "[":
            cfg = replace(cfg, pulse_off_s=round(max(STEP_S, cfg.pulse_off_s - STEP_S), 2))
        else:
            cfg = replace(cfg, nudge_pulses=cfg.nudge_pulses % 3 + 1)
        tray.cfg = cfg
        print(settings(cfg))
    elif key == "o":
        tray.shaker.off()
        print("motor off")
    return True


def recover(tray: Tray, exc: Exception) -> bool:
    """The plug dropped out mid-shake. Make sure the motor is off; True if it is."""
    print(f"lost the plug ({type(exc).__name__}: {exc}), reconnecting...")
    try:
        tray.shaker.off()
    except Exception as again:
        print(f"{again}\n\n*** THE MOTOR MAY STILL BE ON. Pull the plug out of the wall. ***")
        return False
    print("reconnected, motor off. Carry on.")
    return True


def read_key() -> str:
    """One key press, without waiting for Enter. Falls back to a typed line."""
    if not sys.stdin.isatty():
        line = sys.stdin.readline()
        return "" if line == "" else (line.strip()[:1] or "\n")
    import termios
    import tty

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    # Forget keys pressed during the last shake, or five quick taps would queue up
    # five shakes that carry on after you want them to stop.
    termios.tcflush(fd, termios.TCIFLUSH)
    try:
        tty.setraw(fd)
        data = os.read(fd, 32)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    # An arrow key arrives as several characters, one of them "[". It is not a command.
    return "?" if data[:1] == b"\x1b" else data[:1].decode(errors="replace")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-c", "--config")
    ap.add_argument("--host", help="plug address to try before the first login "
                                   "(default: tray.kasa_host)")
    ap.add_argument("--login", action="store_true", help="log in to the plug again")
    args = ap.parse_args()

    logging.basicConfig(level=logging.WARNING, format="%(asctime)s  %(message)s",
                        datefmt="%H:%M:%S")
    cfg = Config.load(args.config)
    tray = Tray(cfg.tray, KasaShaker(args.host or cfg.tray.kasa_host))
    state = {"stuck": 0, "give_up_after": cfg.run.max_pick_failures}

    try:
        if args.login:
            asyncio.run(kasa_login.login())
        print("connecting to the plug...")
        try:
            tray.home()              # connects and switches the plug off
        except LoginNeeded as exc:
            if args.login or not sys.stdin.isatty():
                raise
            print(f"{exc}\n")
            asyncio.run(kasa_login.login())
            tray.home()
    except (ShakerError, KeyboardInterrupt, EOFError) as exc:
        raise SystemExit(f"\n{exc}" if str(exc) else "\nstopped") from None

    print(__doc__.split("Changes made")[0].rstrip())
    print("\nconnected, motor off.  " + settings(tray.cfg))
    motor_off = True                 # every shake that returns has confirmed it
    try:
        while True:
            key = read_key()
            try:
                if not handle(key, tray, state):
                    break
            except Exception as exc:
                motor_off = recover(tray, exc)
                if not motor_off:
                    break
    except KeyboardInterrupt:
        motor_off = False            # may have landed mid-pulse; stop() settles it
    finally:
        try:
            tray.stop()
            motor_off = True
        except Exception as exc:
            print(f"while closing: {exc}")
        print("\n" + ("motor off." if motor_off else "MOTOR NOT CONFIRMED OFF: pull the plug.")
              + "  To keep these settings, put them in config.yaml:\n  " + settings(tray.cfg))
    if not motor_off:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
