"""
bucket_test.py - test the big bucket's motor on its own, from a Mac.

    python bucket_test.py

Pick the menu options in order, 1 to 6. Ctrl-C stops the motor at any time.
Settings are saved in bucket.json and every test is logged to bucket_log.csv,
both next to this file.

Needs:  pip install feetech-servo-sdk pyserial
"""
import csv
import json
import sys
import time
from datetime import datetime
from pathlib import Path

try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
    from serial.tools import list_ports
except ImportError:
    sys.exit("Missing a library. Run:  pip install feetech-servo-sdk pyserial")

HERE = Path(__file__).resolve().parent
SETTINGS = HERE / "bucket.json"
LOG = HERE / "bucket_log.csv"

BUCKET_ID = 7                  # the bucket's number on the full machine
TICKS_PER_DEG = 4096 / 360     # the motor counts 4096 steps per turn
MIDDLE = 2048

# Safety limits
MIN_VOLTS, MAX_VOLTS = 10.5, 12.6   # the motor is rated 6 to 12.6 V
MAX_TEMP_C = 60                     # the motor cuts itself off at 70
MAX_SWING_DEG = 85                  # CAD is clear to 85 deg from the closed stop
BACKOFF_DEG = 2                     # closed sits this far off the hard stop
SPEED = 600                         # steps per second, about 53 deg/s
SLOW = 200                          # about 18 deg/s
ACCEL = 50
FORCE_EMPTY = 300                   # 30.0 % of full torque
FORCE_LOADED = 500                  # 50.0 %

# Motor registers (Waveshare ST servo memory table)
R_ID, R_MIN_ANGLE, R_MAX_ANGLE, R_MODE = 5, 9, 11, 33
R_TORQUE, R_ACCEL, R_GOAL, R_SPEED, R_FORCE, R_LOCK = 40, 41, 42, 46, 48, 55
R_POS, R_VOLTS, R_TEMP, R_CURRENT = 56, 62, 63, 69


class Problem(Exception):
    """Something the person can fix. The message says how."""


class Motor:
    def __init__(self, port, packet, sid):
        self.port, self.packet, self.id = port, packet, sid

    def _try(self, call):
        for _ in range(4):
            # Ctrl-C can land halfway through a message and leave the port marked
            # busy. Clear that, or the "stop" that follows would never be sent.
            self.port.is_using = False
            self.port.ser.reset_input_buffer()
            reply = call()
            if reply[-2] == COMM_SUCCESS:
                return reply[0]
            time.sleep(0.01)
        raise Problem("The motor stopped answering. Check the 12 V plug and the 3-pin cable.")

    def read1(self, reg):
        return self._try(lambda: self.packet.read1ByteTxRx(self.port, self.id, reg))

    def read2(self, reg):
        return self._try(lambda: self.packet.read2ByteTxRx(self.port, self.id, reg))

    def write1(self, reg, value):
        self._try(lambda: self.packet.write1ByteTxRx(self.port, self.id, reg, value))

    def write2(self, reg, value):
        self._try(lambda: self.packet.write2ByteTxRx(self.port, self.id, reg, value))

    def position(self):
        raw = self.read2(R_POS)
        return -(raw & 0x7FFF) if raw & 0x8000 else raw

    def volts(self):
        return self.read1(R_VOLTS) / 10

    def temp(self):
        return self.read1(R_TEMP)

    def amps(self):
        return (self.read2(R_CURRENT) & 0x7FFF) * 0.0065

    def check_safe(self):
        v, t = self.volts(), self.temp()
        if not MIN_VOLTS <= v <= MAX_VOLTS:
            raise Problem(f"The supply reads {v:.1f} V. It must be a 12 V one "
                          f"({MIN_VOLTS} to {MAX_VOLTS} V). Unplug it.")
        if t >= MAX_TEMP_C:
            raise Problem(f"The motor is at {t} C. Let it cool for 10 minutes.")

    def relax(self):
        self.write1(R_TORQUE, 0)

    def hold_here(self):
        self.write2(R_GOAL, max(0, min(4095, self.position())))

    def arm(self, force):
        """Turn the motor on, holding where it is, with a force limit."""
        self.check_safe()
        self.write2(R_FORCE, force)
        self.write1(R_ACCEL, ACCEL)
        self.hold_here()           # first, so it can't jump to an old target
        self.write1(R_TORQUE, 1)

    def go(self, target, speed=SPEED):
        """Move and wait. Stops and holds if it jams. Returns what it measured."""
        target = int(round(target))
        if not 0 <= target <= 4095:
            raise Problem("That move crosses the motor's zero point. Run option 4 again.")
        start = self.position()
        self.write2(R_SPEED, speed)
        self.write2(R_GOAL, target)
        began = moved_at = time.monotonic()
        last, peak = start, 0.0
        try:
            while True:
                time.sleep(0.02)
                now, pos = time.monotonic(), self.position()
                peak = max(peak, self.amps())
                if abs(pos - last) >= 4:
                    last, moved_at = pos, now
                still = now - moved_at
                if abs(target - pos) <= 28 and still > 0.1:      # within 2.5 deg
                    break
                if still > 0.7:
                    raise Problem(f"JAMMED {abs(target - pos) / TICKS_PER_DEG:.0f} deg short of "
                                  "the target. The motor stopped and is holding still.\n"
                                  "Look for something rubbing, or too much weight in the bucket.")
                if now - began > 15:
                    raise Problem("The move took over 15 s, so I stopped it.")
        except (Problem, KeyboardInterrupt):
            self.hold_here()
            raise
        return {"seconds": moved_at - began, "amps": peak,
                "miss_deg": (pos - target) / TICKS_PER_DEG}


# --- connecting ---------------------------------------------------------------
def find_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    ports = [p.device for p in list_ports.comports()
             if p.vid == 0x1A86 or "usbmodem" in p.device or "usbserial" in p.device
             or "wchusb" in p.device]
    if not ports:
        raise Problem("The Mac can't see the board. Check the USB cable (it must carry data, "
                      "not just charge) and click Allow if the Mac asks.")
    if len(ports) > 1:
        raise Problem("Found more than one USB device: " + ", ".join(ports) +
                      "\nUnplug the others, or run:  python bucket_test.py <the right one>")
    return ports[0]


def connect():
    name = find_port()
    port = PortHandler(name)
    try:
        port.openPort()            # opens at 1,000,000 baud, the motor's default
    except Exception as e:
        raise Problem(f"Could not open {name}: {e}\nClose anything else that is using it.")
    packet = PacketHandler(0)
    print(f"Board found: {name}")
    print("Looking for the motor...")
    found = [i for i in range(0, 21) if packet.ping(port, i)[1] == COMM_SUCCESS]
    if not found:
        port.closePort()
        raise Problem("The board is there but no motor answered. Check, in this order:\n"
                      "  1. the 12 V supply is plugged in (USB alone does not run the motor)\n"
                      "  2. the 3-pin cable is pushed all the way in at both ends\n"
                      "  3. both small jumpers on the board are set to B")
    if len(found) > 1:
        port.closePort()
        raise Problem(f"Several motors answered {found}. Plug in only the bucket motor.")
    return Motor(port, packet, found[0])


# --- small helpers ------------------------------------------------------------
def load():
    return json.loads(SETTINGS.read_text()) if SETTINGS.exists() else {}


def save(**values):
    SETTINGS.write_text(json.dumps({**load(), **values}, indent=2))


def log(test, **values):
    row = {"time": datetime.now().isoformat(timespec="seconds"), "test": test, "cycle": "",
           "open_angle_deg": "", "open_s": "", "close_s": "", "peak_amps": "", "miss_deg": "",
           "temp_c": "", "volts": "", "pieces_in": "", "pieces_out": ""}
    row.update(values)
    new = not LOG.exists()
    with LOG.open("a", newline="") as f:
        writer = csv.DictWriter(f, row)
        if new:
            writer.writeheader()
        writer.writerow(row)


def ask_number(question, default, low, high, kind=float):
    while True:
        text = input(f"{question} [{default}]: ").strip()
        try:
            value = kind(text) if text else default
        except ValueError:
            value = None
        if value is not None and low <= value <= high:
            return value
        print(f"  Type a number from {low} to {high}.")


def pause(text):
    input(text + "\n  Press Enter when ready (Ctrl-C to cancel)... ")


def need_setup(motor):
    if motor.id != BUCKET_ID or motor.read1(R_MODE) != 0:
        raise Problem("Run option 2 first.")


def taught(motor):
    """The saved closed and open positions, after checking they still make sense."""
    need_setup(motor)
    s = load()
    if "closed" not in s:
        raise Problem("Run option 4 first, so the script knows where closed and open are.")
    pos, spare = motor.position(), 15 * TICKS_PER_DEG
    low, high = sorted((s["closed"], s["open"]))
    if not low - spare <= pos <= high + spare:
        raise Problem("The bucket isn't between its saved closed and open positions. "
                      "Something slipped or was re-assembled. Run option 4 again.")
    return s["closed"], s["open"]


# --- the menu options ---------------------------------------------------------
def check(motor):
    v = motor.volts()
    print(f"\n  Motor number   {motor.id}" + ("" if motor.id == BUCKET_ID else "  (option 2 makes it 7)"))
    print(f"  Supply         {v:.1f} V")
    print(f"  Temperature    {motor.temp()} C")
    print(f"  Position       {motor.position() / TICKS_PER_DEG:.1f} deg")
    motor.check_safe()
    print("\nPASS: the board, the motor and the supply all look right.")


def setup(motor):
    motor.check_safe()
    motor.relax()
    motor.write1(R_LOCK, 0)                    # allow permanent changes
    time.sleep(0.05)
    motor.write1(R_MODE, 0)                    # go-to-angle mode, not spin mode
    motor.write2(R_MIN_ANGLE, 0)
    motor.write2(R_MAX_ANGLE, 4095)
    if motor.id != BUCKET_ID:
        old = motor.id
        # The motor may answer under either number while it changes, so don't
        # judge this write by its reply. The reads below prove it worked.
        motor.packet.write1ByteTxRx(motor.port, old, R_ID, BUCKET_ID)
        motor.id = BUCKET_ID
        time.sleep(0.1)
        print(f"Motor number changed from {old} to {BUCKET_ID}.")
    motor.write1(R_LOCK, 1)
    time.sleep(0.05)
    if motor.read1(R_ID) != BUCKET_ID or motor.read1(R_MODE) != 0:
        raise Problem("The settings didn't stick. Unplug the 12 V, plug it back in, try again.")
    print("PASS: the motor is number 7 and in go-to-angle mode. This is saved in the motor.")


def wiggle(motor):
    need_setup(motor)
    print("The motor turns about 20 degrees one way, then back.")
    pause("Only do this with the motor NOT attached to the bucket. Keep fingers off the disc.")
    motor.arm(FORCE_EMPTY)
    start = max(0, min(4095, motor.position()))
    step = 20 * TICKS_PER_DEG
    there = motor.go(start + step if start < MIDDLE else start - step, SLOW)
    back = motor.go(start, SLOW)
    motor.relax()
    print(f"  Peak current {max(there['amps'], back['amps']):.2f} A, "
          f"came back to within {abs(back['miss_deg']):.1f} deg")
    print("PASS if you saw it turn and come back smoothly.")


def teach(motor):
    need_setup(motor)
    print("You move the bucket by hand and the script remembers two positions.")
    pause("The motor is about to go limp, so HOLD THE TRAY.")
    motor.relax()
    pause("\nCLOSED: slowly lift the tray until it just touches the holder. Hold it there.")
    motor.write1(R_TORQUE, 128)                # "call this position the middle"
    time.sleep(0.3)
    motor.relax()
    stop = motor.position()
    if abs(stop - MIDDLE) > 30:
        raise Problem("The motor didn't accept the closed position. Try option 4 again.")
    pause("\nOPEN: slowly tip the tray down to where parts would all slide out. Hold it there.")
    swing = (motor.position() - stop) / TICKS_PER_DEG
    if abs(swing) < 15:
        raise Problem(f"That was only {abs(swing):.0f} deg of movement. Try again and tip it further.")
    way = 1 if swing > 0 else -1
    if abs(swing) > MAX_SWING_DEG:
        print(f"  That was {abs(swing):.0f} deg. I'm limiting it to {MAX_SWING_DEG} so it can't hit anything.")
        swing = way * MAX_SWING_DEG
    closed = stop + way * BACKOFF_DEG * TICKS_PER_DEG
    save(closed=round(closed), open=round(stop + swing * TICKS_PER_DEG))
    print(f"\nSaved. Closed to open is {abs(swing) - BACKOFF_DEG:.0f} deg.")
    pause("Let go of the tray and keep hands clear. The motor will now close it slowly.")
    motor.arm(FORCE_EMPTY)
    motor.go(closed, SLOW)
    print("PASS if the tray closed and stopped just short of the holder.")


def cycles(motor):
    closed, open_ = taught(motor)
    n = ask_number("How many open-and-close cycles?", 10, 1, 500, int)
    pause("The tray must be EMPTY. Hands clear of the hinge and the tray edge.")
    motor.arm(FORCE_EMPTY)
    motor.go(closed, SLOW)
    worst = 0.0
    for i in range(1, n + 1):
        motor.check_safe()
        out = motor.go(open_)
        back = motor.go(closed)
        amps = max(out["amps"], back["amps"])
        miss = max(abs(out["miss_deg"]), abs(back["miss_deg"]))
        worst = max(worst, miss)
        temp = motor.temp()
        print(f"  {i:3d}/{n}  open {out['seconds']:.1f} s  close {back['seconds']:.1f} s  "
              f"peak {amps:.2f} A  off by {miss:.1f} deg  {temp} C")
        log("cycles", cycle=i, open_angle_deg=round(abs(open_ - closed) / TICKS_PER_DEG, 1),
            open_s=round(out["seconds"], 2), close_s=round(back["seconds"], 2),
            peak_amps=round(amps, 2), miss_deg=round(miss, 2), temp_c=temp, volts=motor.volts())
        time.sleep(0.3)
    print(f"PASS: {n} of {n} cycles with no jam. Worst miss {worst:.1f} deg.")


def dose(motor):
    closed, open_ = taught(motor)
    full = abs(open_ - closed) / TICKS_PER_DEG
    way = 1 if open_ > closed else -1
    s = load()
    print("Start with a small handful of parts. Never load more than 3 lb (1.4 kg).")
    motor.arm(FORCE_LOADED)
    motor.go(closed, SLOW)
    while True:
        s["dose_angle"] = ask_number("\nTip how many degrees?",
                                     min(s.get("dose_angle", 40.0), round(full, 1)), 5, round(full, 1))
        s["dose_hold"] = ask_number("Hold it there for how many seconds?", s.get("dose_hold", 0.3), 0, 10)
        pieces_in = ask_number("How many pieces are in the bucket now?", 20, 0, 5000, int)
        pause("Hands clear.")
        motor.check_safe()
        out = motor.go(closed + way * s["dose_angle"] * TICKS_PER_DEG)
        time.sleep(s["dose_hold"])
        back = motor.go(closed)
        pieces_out = ask_number("How many pieces fell out?", 0, 0, 5000, int)
        open_s = out["seconds"] + s["dose_hold"]
        log("dose", open_angle_deg=s["dose_angle"], open_s=round(open_s, 2),
            close_s=round(back["seconds"], 2), peak_amps=round(max(out["amps"], back["amps"]), 2),
            temp_c=motor.temp(), volts=motor.volts(), pieces_in=pieces_in, pieces_out=pieces_out)
        save(dose_angle=s["dose_angle"], dose_hold=s["dose_hold"])
        print("  Too many out: tip less or hold for less time. Too few: tip more.")
        if input("Try again? (y/n) [y]: ").strip().lower().startswith("n"):
            break
    target = closed + way * s["dose_angle"] * TICKS_PER_DEG
    print("\nSend these lines to the team. They go in the machine's config.yaml:\n")
    print("bucket:")
    print(f"  closed_deg: {closed / TICKS_PER_DEG:.1f}")
    print(f"  open_deg: {target / TICKS_PER_DEG:.1f}")
    print(f"  dose_pieces: {pieces_out}")
    print(f"  open_s: {open_s:.1f}")


MENU = [("Check the board, motor and supply", check),
        ("Set up the motor (once)", setup),
        ("Wiggle the bare motor", wiggle),
        ("Teach closed and open", teach),
        ("Cycle test, empty tray", cycles),
        ("Dose test, with parts", dose)]


def main():
    motor = None
    print("Big bucket test. Ctrl-C stops the motor.")
    while True:
        print()
        for i, (label, _) in enumerate(MENU, 1):
            print(f"  {i}  {label}")
        print("  q  Quit")
        try:
            choice = input("Pick one: ").strip().lower()
        except (KeyboardInterrupt, EOFError):
            choice = "q"
        if choice == "q":
            break
        if choice not in {str(i) for i in range(1, len(MENU) + 1)}:
            continue
        try:
            motor = motor or connect()
            MENU[int(choice) - 1][1](motor)
        except KeyboardInterrupt:
            print("\nStopped.")
        except Problem as e:
            print(f"\n{e}")
            if motor and "stopped answering" in str(e):
                motor.port.closePort()
                motor = None                   # look for it again next time
        except OSError as e:                   # USB unplugged
            print(f"\nLost the USB connection ({e}). Plug it back in and try again.")
            motor = None
    if motor:
        try:
            input("Hold the tray, then press Enter. The motor goes limp and the tray can drop. ")
            motor.relax()
        except (Problem, OSError, KeyboardInterrupt, EOFError):
            print("The motor may still be on. Unplug the 12 V supply.")


if __name__ == "__main__":
    main()
