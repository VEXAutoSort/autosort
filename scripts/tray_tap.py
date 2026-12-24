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

Changes made with + - ] [ n last for this session only. When a setting works,
copy the printed values into config.yaml under tray:.

    python scripts/tray_tap.py
    python scripts/tray_tap.py --host 192.168.1.38
"""
from __future__ import annotations

import argparse
import logging
import sys
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from autosort.config import Config  # noqa: E402
from autosort.hardware.mechanisms import Tray  # noqa: E402
from autosort.hardware.shaker import MIN_PULSE_S, KasaShaker  # noqa: E402

STEP_S = 0.1


def settings(cfg) -> str:
    return (f"pulse_on_s: {cfg.pulse_on_s:.1f}   pulse_off_s: {cfg.pulse_off_s:.1f}   "
            f"nudge_pulses: {cfg.nudge_pulses}   dose_pulses: {cfg.dose_pulses}")


def handle(key: str, tray: Tray, state: dict) -> bool:
    """Act on one key. Returns False when it is time to quit."""
    cfg = tray.cfg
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
    elif key in ("q", "\x03", "\x04"):
        return False
    return True


def read_key() -> str:
    """One key press, without waiting for Enter. Falls back to a typed line."""
    if not sys.stdin.isatty():
        line = sys.stdin.readline()
        return "q" if line == "" else (line.strip()[:1] or "\n")
    import termios
    import tty

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-c", "--config")
    ap.add_argument("--host", help="plug address (default: tray.kasa_host)")
    args = ap.parse_args()

    logging.basicConfig(level=logging.WARNING, format="%(asctime)s  %(message)s",
                        datefmt="%H:%M:%S")
    cfg = Config.load(args.config)
    tray = Tray(cfg.tray, KasaShaker(args.host or cfg.tray.kasa_host))
    state = {"stuck": 0, "give_up_after": cfg.run.max_pick_failures}

    print(__doc__.split("Changes made")[0].rstrip())
    tray.home()                      # connects and switches the plug off
    print("\nconnected, motor off.  " + settings(tray.cfg))
    try:
        while handle(read_key(), tray, state):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        tray.stop()
        print("\nmotor off.  To keep these settings, put them in config.yaml:\n  "
              + settings(tray.cfg))


if __name__ == "__main__":
    main()
