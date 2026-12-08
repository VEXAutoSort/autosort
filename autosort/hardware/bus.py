"""The servo bus every mechanism except the arm sits on.

Bucket, tray and ramp are all Feetech-style serial servos on one half-duplex bus,
each answering to its own id. One `Bus` owns the port; each mechanism holds a
reference to it and only ever touches its own ids.
"""
from __future__ import annotations

import logging
import threading
import time

log = logging.getLogger("autosort.hardware")

BAUD = 1_000_000


class Bus:
    """Serial servo bus. Thread-safe, because the arm and ramp run concurrently."""

    def __init__(self, port: str):
        self.port = port
        self._lock = threading.Lock()
        self._handle = None

    def open(self) -> None:
        from scservo_sdk import PacketHandler, PortHandler

        port = PortHandler(self.port)
        if not port.openPort():
            raise RuntimeError(f"could not open servo bus on {self.port}")
        port.setBaudRate(BAUD)
        self._handle = (port, PacketHandler(0))
        log.info("servo bus open on %s", self.port)

    def move(self, servo_id: int, degrees: float, speed: int = 600) -> None:
        """Send one servo to an absolute angle. Returns as soon as the command is sent."""
        with self._lock:
            port, packet = self._require()
            packet.write2ByteTxRx(port, servo_id, ADDR_GOAL_SPEED, speed)
            packet.write2ByteTxRx(port, servo_id, ADDR_GOAL_POSITION, _to_ticks(degrees))

    def read_degrees(self, servo_id: int) -> float:
        with self._lock:
            port, packet = self._require()
            ticks, _, _ = packet.read2ByteTxRx(port, servo_id, ADDR_PRESENT_POSITION)
            return _to_degrees(ticks)

    def torque(self, servo_id: int, on: bool) -> None:
        with self._lock:
            port, packet = self._require()
            packet.write1ByteTxRx(port, servo_id, ADDR_TORQUE_ENABLE, 1 if on else 0)

    def scan(self, ids: list[int]) -> list[int]:
        """Which of these ids answer. Used by `python -m autosort.hardware.bus`."""
        found = []
        for i in ids:
            try:
                self.read_degrees(i)
                found.append(i)
            except Exception:
                pass
        return found

    def close(self) -> None:
        if self._handle is not None:
            self._handle[0].closePort()
            self._handle = None

    def _require(self):
        if self._handle is None:
            raise RuntimeError("servo bus is not open — call open() first")
        return self._handle


# Feetech STS/SCS control table
ADDR_TORQUE_ENABLE = 40
ADDR_GOAL_POSITION = 42
ADDR_GOAL_SPEED = 46
ADDR_PRESENT_POSITION = 56

TICKS_PER_REV = 4096


def _to_ticks(degrees: float) -> int:
    return int(round(degrees * TICKS_PER_REV / 360.0)) % TICKS_PER_REV


def _to_degrees(ticks: int) -> float:
    return ticks * 360.0 / TICKS_PER_REV


KEY_HELP = """\
  left/right  nudge by the step     [ / ]  step half / double     t  torque off (move by hand) / on
  SPACE       record this angle     h  print this help            q  quit"""


def read_key(fd) -> str:
    """One keypress as a short name, or "" if nothing arrives within 100ms.

    Arrow keys come in as ESC [ A/B/C/D, so a lone ESC has to be followed up on;
    escape sequences we have no use for are swallowed rather than read as keys.
    """
    import os
    import select

    if not select.select([fd], [], [], 0.1)[0]:
        return ""
    ch = os.read(fd, 1)
    if ch == b"\x1b":
        seq = b""
        while select.select([fd], [], [], 0.02)[0]:
            seq += os.read(fd, 1)
            if seq[-1:].isalpha() or seq[-1:] == b"~":
                break
        return {b"[A": "up", b"[B": "down", b"[C": "right", b"[D": "left"}.get(seq, "")
    return {b" ": "space", b"q": "q", b"t": "t", b"[": "[", b"]": "]", b"h": "h",
            b"\x03": "q"}.get(ch, "")


def jog(bus: "Bus", servo_id: int, step: float = 2.0) -> list[float]:
    """Walk a servo to an angle with the arrow keys and record it.

    This is how every servo angle in config.yaml gets filled in: jog the bucket
    until it just holds the pieces back, press SPACE, and that number is
    `bucket.closed_deg`. Returns the recorded angles in the order they were taken.
    """
    import sys
    import termios
    import tty

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    bus.torque(servo_id, True)
    goal = bus.read_degrees(servo_id)
    torque_on = True
    marks: list[float] = []
    print(f"jog id {servo_id}")
    print(KEY_HELP)
    try:
        tty.setcbreak(fd)
        while True:
            here = bus.read_degrees(servo_id)
            state = "torque ON " if torque_on else "torque OFF"
            print(f"\r  {state}  at {here:7.2f}  goal {goal:7.2f}  step {step:5.2f}   ",
                  end="", flush=True)
            key = read_key(fd)
            if key == "q":
                break
            if key in ("right", "up", "left", "down"):
                if not torque_on:
                    bus.torque(servo_id, True)
                    torque_on = True
                    goal = here
                goal += step if key in ("right", "up") else -step
                bus.move(servo_id, goal, speed=200)
            elif key == "[":
                step = max(0.1, step / 2)
            elif key == "]":
                step = min(45.0, step * 2)
            elif key == "t":
                torque_on = not torque_on
                bus.torque(servo_id, torque_on)
                if torque_on:
                    goal = bus.read_degrees(servo_id)
            elif key == "space":
                marks.append(here)
                print(f"\n  recorded #{len(marks)}: {here:.2f} deg")
            elif key == "h":
                print("\n" + KEY_HELP)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print()
    if marks:
        print("recorded: " + ", ".join(f"{m:.2f}" for m in marks))
    return marks


def main() -> None:
    """Bring-up and calibration CLI. See docs/CALIBRATION.md.

        python -m autosort.hardware.bus scan
        python -m autosort.hardware.bus where 7
        python -m autosort.hardware.bus torque 7 off
        python -m autosort.hardware.bus move 7 42
        python -m autosort.hardware.bus jog 7
    """
    import argparse

    ap = argparse.ArgumentParser(prog="autosort.hardware.bus")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    sub = ap.add_subparsers(dest="command", required=True)
    sub.add_parser("scan", help="which servo ids answer")
    p = sub.add_parser("where", help="print one servo's angle until Ctrl-C")
    p.add_argument("id", type=int)
    p = sub.add_parser("torque", help="free a servo so it can be moved by hand")
    p.add_argument("id", type=int)
    p.add_argument("state", choices=["on", "off"])
    p = sub.add_parser("move", help="send a servo to an angle")
    p.add_argument("id", type=int)
    p.add_argument("degrees", type=float)
    p = sub.add_parser("jog", help="walk a servo with the arrow keys and record angles")
    p.add_argument("id", type=int)
    p.add_argument("--step", type=float, default=2.0, help="degrees per keypress")
    args = ap.parse_args()

    bus = Bus(args.port)
    bus.open()
    try:
        if args.command == "scan":
            found = bus.scan(list(range(1, 21)))
            print(f"servos answering on {args.port}: {found}")
            for i in found:
                print(f"  id {i}: {bus.read_degrees(i):7.2f} deg")
        elif args.command == "where":
            print("Ctrl-C to stop")
            while True:
                print(f"\rid {args.id}: {bus.read_degrees(args.id):7.2f} deg", end="", flush=True)
                time.sleep(0.1)
        elif args.command == "torque":
            bus.torque(args.id, args.state == "on")
            print(f"id {args.id} torque {args.state}")
        elif args.command == "move":
            bus.move(args.id, args.degrees)
            print(f"id {args.id} -> {args.degrees:.1f} deg")
        elif args.command == "jog":
            jog(bus, args.id, step=args.step)
    except KeyboardInterrupt:
        print()
    finally:
        bus.close()


if __name__ == "__main__":
    main()
