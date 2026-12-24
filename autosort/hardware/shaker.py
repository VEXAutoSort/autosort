"""What makes the tray vibrate.

The real tray is a sprung plate with a sealed 12 V vibration motor hung under it.
The motor's speed is set once, by the knob on its adapter (about 40%), and a Kasa
HS103 smart plug switches the adapter on and off. Software only decides when and
for how long, so the tray is driven in pulses: on for a moment, off long enough
for the plate to stop, repeat.

Why pulses instead of one long shake: the motor keeps adding energy for as long
as it runs, and light parts (nylon spacers) build up enough bounce to clear the
wall. A short burst spreads a pile; the pause lets everything land before the
next one.

Two drivers share one interface, `pulses(n, on_s, off_s)` and `off()`:

    KasaShaker    the smart plug (tray.driver: kasa) — the machine as built
    ServoShaker   a bus servo swung a few degrees (tray.driver: servo)

Safety: the plug is switched off when the shaker opens, after every pulse train
even if it raised, and when the machine stops. If the program is killed hard,
run `python -m autosort.hardware.shaker off`, or pull the plug.
"""
from __future__ import annotations

import asyncio
import logging
import os
import time

from . import kasa_login
from .kasa_login import LoginNeeded, ShakerError

log = logging.getLogger("autosort.hardware")

# The plug answers in about 15 ms, 56 ms at worst (40 queries, bench PC, Dec 24), so
# Wi-Fi is not the limit. Below this, whether the 12 V adapter has even started the
# motor is the question, and only watching the tray answers it.
MIN_PULSE_S = 0.1
# Worst case for finding the plug again after the router moved it: the old address
# times out, a network search, then the new address.
CONNECT_EXTRA_S = 12.0


class KasaShaker:
    """The vibration motor's adapter on a Kasa smart plug.

    One connection is opened at start and reused for every pulse, because
    connecting costs about as long as a pulse. Which plug, and its login, come
    from the one-time login (kasa_login.py). Without one, `host` is tried with the
    KASA_USERNAME and KASA_PASSWORD environment variables, if set.

    Anything that stops the plug being used raises ShakerError, whose message says
    what to do.
    """

    def __init__(self, host: str, timeout_s: float = 3.0):
        self.host = host
        self.timeout_s = timeout_s
        self._loop: asyncio.AbstractEventLoop | None = None
        self._dev = None

    # --- connection -------------------------------------------------------------
    def open(self) -> None:
        if self._loop is None:
            self._loop = asyncio.new_event_loop()
        try:
            self._dev = self._run(self._connect(), extra_s=CONNECT_EXTRA_S)
            self._run(self._dev.turn_off())
        except BaseException:
            # this program has switched nothing on yet, so there is nothing to undo
            self._drop()
            self._loop.close()
            self._loop = None
            raise
        log.info("shaker plug at %s connected, off", self.host)

    def close(self) -> None:
        if self._loop is None:
            return
        try:
            self.off()
        finally:
            self._drop()
            self._loop.close()
            self._loop = None

    # --- driving ----------------------------------------------------------------
    def pulses(self, n: int, on_s: float, off_s: float) -> None:
        """n bursts of on_s seconds, off_s apart. Always ends with the plug off."""
        self._require()
        self._run(self._pulses(n, on_s, off_s), extra_s=n * (on_s + off_s))

    def off(self) -> None:
        """Switch the motor off, reconnecting once if the link dropped."""
        if self._loop is None:
            return
        # Ctrl-C in the middle of a pulse train leaves it pending on the loop,
        # and it would carry on (and switch the motor back on) the next time the
        # loop runs. Cancel it first; its own cleanup switches the plug off.
        pending = [t for t in asyncio.all_tasks(self._loop) if not t.done()]
        for task in pending:
            task.cancel()
        if pending:
            self._loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
        try:
            self._run(self._dev.turn_off())
        except Exception as first:
            log.warning("shaker off failed (%s), reconnecting", first)
            self._drop()
            self._dev = self._run(self._connect(), extra_s=CONNECT_EXTRA_S)
            self._run(self._dev.turn_off())

    def _drop(self) -> None:
        """Close the connection, if there is one, without minding how it goes."""
        dev, self._dev = self._dev, None
        if dev is not None:
            try:
                self._run(dev.disconnect())
            except Exception as exc:
                log.warning("shaker disconnect: %s", exc)

    async def _pulses(self, n: int, on_s: float, off_s: float) -> None:
        try:
            for i in range(n):
                await self._dev.turn_on()
                await asyncio.sleep(on_s)
                await self._dev.turn_off()
                if i < n - 1:
                    await asyncio.sleep(off_s)
        finally:
            # turn_on may have landed even if something after it raised
            try:
                await self._dev.turn_off()
            except Exception as exc:
                log.error("could not switch the shaker off: %s", exc)
                raise

    async def _connect(self):
        saved = kasa_login.load()
        if saved is not None:
            return await kasa_login.connect_saved(saved, self.timeout_s)

        from kasa import AuthenticationError, Discover, KasaException

        dev = None
        try:
            dev = await Discover.discover_single(
                self.host,
                username=os.environ.get("KASA_USERNAME") or None,
                password=os.environ.get("KASA_PASSWORD") or None,
                timeout=int(max(1, self.timeout_s)),
                discovery_timeout=int(max(1, self.timeout_s)),
            )
            if dev is not None:
                await dev.update()
                return dev
        except (KasaException, OSError) as exc:
            if dev is not None:
                await dev.disconnect()
            if isinstance(exc, AuthenticationError):
                raise LoginNeeded(f"The plug at {self.host} needs your Kasa login. Log in once: "
                                  "python scripts/tray_tap.py --login") from exc
        raise await kasa_login.explain_missing(self.host)

    def _run(self, coro, extra_s: float = 0.0):
        assert self._loop is not None
        return self._loop.run_until_complete(
            asyncio.wait_for(coro, timeout=self.timeout_s * 2 + extra_s))

    def _require(self) -> None:
        if self._dev is None:
            raise RuntimeError("shaker is not open — call open() first")


class ServoShaker:
    """A bus servo swung back and forth a few degrees — the earlier tray design."""

    def __init__(self, bus, servo_id: int, shake_deg: float, shake_hz: float):
        self.bus = bus
        self.servo_id = servo_id
        self.shake_deg = shake_deg
        self.shake_hz = shake_hz

    def open(self) -> None:
        self.off()

    def close(self) -> None:
        self.off()

    def pulses(self, n: int, on_s: float, off_s: float) -> None:
        half_period = 1.0 / (2 * self.shake_hz)
        try:
            for i in range(n):
                end = time.monotonic() + on_s
                sign = 1
                while time.monotonic() < end:
                    self.bus.move(self.servo_id, sign * self.shake_deg, speed=0)
                    time.sleep(half_period)
                    sign = -sign
                self.bus.move(self.servo_id, 0.0)
                if i < n - 1:
                    time.sleep(off_s)
        finally:
            self.off()

    def off(self) -> None:
        self.bus.move(self.servo_id, 0.0)


def main() -> None:
    """Bench the plug on its own, no servos or camera needed.

        python -m autosort.hardware.shaker pulse 3              3 pulses, config timings
        python -m autosort.hardware.shaker pulse 5 --on 0.5 --off 1.0
        python -m autosort.hardware.shaker off                  after a crash
    """
    import argparse

    from ..config import Config

    ap = argparse.ArgumentParser(prog="autosort.hardware.shaker", description=main.__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-c", "--config")
    ap.add_argument("--host", help="plug address (default: tray.kasa_host)")
    sub = ap.add_subparsers(dest="command", required=True)
    p = sub.add_parser("pulse")
    p.add_argument("n", type=int, nargs="?", default=1)
    p.add_argument("--on", type=float, help="seconds on (default: tray.pulse_on_s)")
    p.add_argument("--off", type=float, help="seconds off (default: tray.pulse_off_s)")
    sub.add_parser("off")
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s  %(message)s", datefmt="%H:%M:%S")
    cfg = Config.load(args.config)
    shaker = KasaShaker(args.host or cfg.tray.kasa_host)
    try:
        shaker.open()
    except ShakerError as exc:
        raise SystemExit(str(exc)) from exc
    try:
        if args.command == "pulse":
            on_s = args.on if args.on is not None else cfg.tray.pulse_on_s
            off_s = args.off if args.off is not None else cfg.tray.pulse_off_s
            start = time.monotonic()
            shaker.pulses(args.n, on_s, off_s)
            print(f"{args.n} x {on_s:.2f}s on / {off_s:.2f}s off took "
                  f"{time.monotonic() - start:.2f}s")
    except KeyboardInterrupt:
        print()
    finally:
        shaker.close()
        print("shaker off")


if __name__ == "__main__":
    main()
