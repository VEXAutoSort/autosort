"""Finding the tray's smart plug, and logging in to it once.

Newer HS103 firmware (encryption "KLAP") refuses every command, including
`kasa discover`, without the login of the Kasa account the plug was set up with.
And the router can hand the plug a new address at any time. So this logs in once,
by asking, and remembers two things in ~/.config/autosort/shaker.json:

    the plug's MAC address     found again wherever the router moved it, and never
                               confused with another plug that took its old address
    a hash of the login        what the plug itself checks; not the password

The file is readable only by its owner and is not in the repo. Treat it like a
key all the same: on this network it can switch this account's Kasa plugs.
"""
from __future__ import annotations

import asyncio
import getpass
import hashlib
import json
import logging
import os
from dataclasses import dataclass
from pathlib import Path

log = logging.getLogger("autosort.hardware")

SEARCH_S = 3            # how long to wait for plugs to answer a broadcast
LOGIN_TRIES = 3


class ShakerError(RuntimeError):
    """The plug could not be used. The message says what to do about it."""


class LoginNeeded(ShakerError):
    """The plug answered, but it wants a login we do not have or no longer works."""


@dataclass
class Saved:
    host: str
    mac: str
    alias: str
    config: dict                     # kasa DeviceConfig: protocol + login hash


def path() -> Path:
    override = os.environ.get("AUTOSORT_SHAKER_LOGIN")
    return Path(override) if override else Path.home() / ".config" / "autosort" / "shaker.json"


def load() -> Saved | None:
    try:
        return Saved(**json.loads(path().read_text()))
    except FileNotFoundError:
        return None
    except (ValueError, TypeError) as exc:
        log.warning("ignoring unreadable %s: %s", path(), exc)
        return None


def save(saved: Saved) -> None:
    target = path()
    target.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    tmp = target.with_suffix(".tmp")
    tmp.unlink(missing_ok=True)
    # created private, so the hash is never readable by others even for a moment
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w") as f:
        json.dump(saved.__dict__, f, indent=1)
    tmp.replace(target)


def owner_hash(email: str) -> str:
    """What a plug reports as its owner: the MD5 of the account email."""
    return hashlib.md5(email.encode()).hexdigest().upper()


def _same_mac(a: str | None, b: str | None) -> bool:
    def bare(mac):
        return (mac or "").replace(":", "").replace("-", "").upper()
    return bool(bare(a)) and bare(a) == bare(b)


async def find_plugs() -> list[tuple]:
    """Every Kasa plug that answers on this network, as (device, owner hash).

    Needs no login: a locked plug still says what it is and who owns it.
    """
    from kasa import Discover

    owners: dict[str, str] = {}

    def raw(packet):
        result = packet.get("discovery_response", {}).get("result") or {}
        owners[packet.get("meta", {}).get("ip", "")] = result.get("owner") or ""

    found = await Discover.discover(discovery_timeout=SEARCH_S, on_discovered_raw=raw)
    return [(dev, owners.get(ip, "")) for ip, dev in found.items()
            if dev.device_type.value == "plug"]


async def connect_saved(saved: Saved, timeout_s: float):
    """The remembered plug, wherever it is now. Checks its MAC before returning it."""
    from kasa import AuthenticationError

    error: Exception | None = None
    try:
        dev = await _connect_at(saved, saved.host, timeout_s)
        if dev is not None:
            return dev
    except Exception as exc:          # moved, off, or another device has its address
        error = exc

    log.info("plug is not at %s, searching the network", saved.host)
    for dev, _owner in await find_plugs():
        if not _same_mac(dev.mac, saved.mac):
            continue
        try:
            found = await _connect_at(saved, dev.host, timeout_s)
        except AuthenticationError as exc:
            raise LoginNeeded(
                f"The plug at {dev.host} no longer accepts the saved login. "
                "Log in again: python scripts/tray_tap.py --login") from exc
        except Exception as exc:
            error = exc
            break
        if found is not None:
            if dev.host != saved.host:
                log.info("plug moved from %s to %s", saved.host, dev.host)
                saved.host = dev.host
                save(saved)
            return found
    raise ShakerError(
        f"Can't reach the tray's plug ({saved.alias or saved.mac}). Check that its light is on "
        "and that it works in the Kasa app, and that this computer is on the same network."
    ) from error


async def _connect_at(saved: Saved, host: str, timeout_s: float):
    """Connect at one address. None if a different plug answers there."""
    from kasa import Device, DeviceConfig

    config = DeviceConfig.from_dict({**saved.config, "host": host})
    dev = await asyncio.wait_for(Device.connect(config=config), timeout_s)
    if _same_mac(dev.mac, saved.mac):
        return dev
    await dev.disconnect()
    return None


async def explain_missing(host: str) -> ShakerError:
    """No saved login, and nothing usable at the configured address: say what is there."""
    plugs = await find_plugs()
    if not plugs:
        return ShakerError(
            f"No Kasa plug at {host}, and none answered anywhere on this network. Check that "
            "its light is on and that it works in the Kasa app, and that this computer is on "
            "the same network.")
    seen = ", ".join(f"{dev.model} at {dev.host}" for dev, _ in plugs)
    return LoginNeeded(f"The plug isn't set up on this computer yet (found: {seen}). "
                       "Log in once: python scripts/tray_tap.py --login")


async def login(ask=input, ask_secret=getpass.getpass, say=print, timeout_s: float = 8.0) -> Saved:
    """Ask for the Kasa login, prove it on the plug, pick the tray's plug, remember it.

    Nothing is switched on or off here.
    """
    from kasa import AuthenticationError, Credentials, Device

    say("Looking for the plug...")
    plugs = await find_plugs()
    if not plugs:
        raise await explain_missing("any address")
    say("Found: " + ", ".join(f"{dev.model} at {dev.host}" for dev, _ in plugs))
    say("\nLog in with the email and password you use in the Kasa app. The password is not\n"
        "shown while you type and is not saved. Capital letters matter in both.")

    for _ in range(LOGIN_TRIES):
        email = ask("Kasa email: ").strip()
        owners = {owner for _, owner in plugs if owner}
        if owners and owner_hash(email) not in owners and owner_hash(email.lower()) in owners:
            email = email.lower()
        email_ok = not owners or owner_hash(email) in owners
        if not email_ok:
            say("  Note: the plug says it belongs to a different email. Trying anyway.")
        creds = Credentials(email, ask_secret("Kasa password: "))

        opened, last = [], None
        for dev, _ in plugs:
            config = dev.config
            config.credentials, config.credentials_hash = creds, None
            try:
                opened.append(await asyncio.wait_for(Device.connect(config=config), timeout_s))
            except AuthenticationError:
                pass
            except Exception as exc:
                last = exc
        try:
            if opened:
                return _remember(_choose(opened, ask, say), say)
        finally:
            for dev in opened:
                await dev.disconnect()
        if last is not None:
            raise ShakerError(f"The plug stopped answering during login: {last}") from last
        if email_ok:
            say("  Right email, wrong password.")
        else:
            say("  Not accepted. Use the email shown in the Kasa app under Menu > your account.")
    raise LoginNeeded(
        "The plug did not accept that login. If you changed the Kasa password recently, the plug "
        "may still have the old one: open the Kasa app near the plug, or remove and re-add it.")


def _choose(plugs: list, ask, say):
    """Which plug is the tray's. Always confirmed: the wrong one could switch anything."""
    say("")
    for i, dev in enumerate(plugs, 1):
        say(f"  {i}. {dev.alias or 'unnamed'}  ({dev.model} at {dev.host}, "
            f"{'on' if dev.is_on else 'off'})")
    if len(plugs) == 1:
        answer = ask("Is that the plug the tray's shaker is on? [y/n] ").strip().lower()
        if answer in ("y", "yes"):
            return plugs[0]
        raise ShakerError("OK, nothing saved. Plug in the tray's plug and log in again.")
    answer = ask(f"Which one is the tray's shaker on? [1-{len(plugs)}] ").strip()
    if answer.isdigit() and 1 <= int(answer) <= len(plugs):
        return plugs[int(answer) - 1]
    raise ShakerError("That isn't one of the numbers. Nothing saved; log in again.")


def _remember(dev, say) -> Saved:
    saved = Saved(host=dev.host, mac=dev.mac, alias=dev.alias or "",
                  config=dev.config.to_dict_control_credentials(
                      credentials_hash=dev.credentials_hash or ""))
    save(saved)
    say(f"Saved. This computer now knows the tray's plug ({saved.alias or saved.mac}).\n")
    return saved
