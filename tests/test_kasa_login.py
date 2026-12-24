"""Finding and logging in to the plug, against a fake network of plugs."""
from __future__ import annotations

import asyncio
import stat
import types

import pytest

from autosort.hardware import kasa_login
from autosort.hardware.kasa_login import LoginNeeded, ShakerError
from autosort.hardware.shaker import KasaShaker

EMAIL, PASSWORD = "sid@example.com", "Secret1"
TRAY_MAC, LAMP_MAC = "F0:A7:31:00:00:01", "F0:A7:31:00:00:02"


class Config:
    def __init__(self, host, credentials=None, credentials_hash=None):
        self.host, self.credentials, self.credentials_hash = host, credentials, credentials_hash

    @classmethod
    def from_dict(cls, d):
        return cls(d["host"], credentials_hash=d.get("credentials_hash"))

    def to_dict_control_credentials(self, *, credentials_hash=None):
        return {"host": self.host, "credentials_hash": credentials_hash}


class Network:
    """Plugs by address. Moving one is a matter of changing the key."""

    def __init__(self):
        self.plugs = {}
        self.password = PASSWORD
        self.switched = []

    def add(self, host, mac, alias):
        self.plugs[host] = (mac, alias)

    def device(self, host, config=None):
        mac, alias = self.plugs[host]

        async def turn(state):
            if self.plugs.get(host, ("",))[0] != mac:
                raise ConnectionError("plug is gone")
            self.switched.append((mac, state))

        async def disconnect():
            pass

        return types.SimpleNamespace(
            host=host, mac=mac, alias=alias, model="HS103", is_on=False,
            device_type=types.SimpleNamespace(value="plug"),
            config=config or Config(host), credentials_hash=f"hash:{self.password}",
            turn_on=lambda: turn("on"), turn_off=lambda: turn("off"), disconnect=disconnect)


@pytest.fixture
def net(fake_kasa):
    net = Network()

    class Discover:
        @staticmethod
        async def discover(*, discovery_timeout, on_discovered_raw):
            for host in net.plugs:
                on_discovered_raw({"meta": {"ip": host}, "discovery_response": {
                    "result": {"owner": kasa_login.owner_hash(EMAIL)}}})
            return {host: net.device(host) for host in net.plugs}

        @staticmethod
        async def discover_single(host, **kwargs):
            if host not in net.plugs:
                raise fake_kasa.KasaException("timed out")
            dev = net.device(host)

            async def update():
                raise fake_kasa.AuthenticationError("challenge")
            dev.update = update
            return dev

    class Device:
        @staticmethod
        async def connect(config):
            if config.host not in net.plugs:
                raise fake_kasa.KasaException("connection reset")
            creds = config.credentials
            ok = (creds == (EMAIL, net.password) if creds
                  else config.credentials_hash == f"hash:{net.password}")
            if not ok:
                raise fake_kasa.AuthenticationError("challenge")
            return net.device(config.host, config)

    fake_kasa.Discover, fake_kasa.Device, fake_kasa.DeviceConfig = Discover, Device, Config
    fake_kasa.Credentials = lambda user, password: (user, password)
    return net


def log_in(answers, passwords=(PASSWORD,)):
    answers, passwords, said = iter(answers), iter(passwords), []
    saved = asyncio.run(kasa_login.login(ask=lambda _: next(answers),
                                         ask_secret=lambda _: next(passwords), say=said.append))
    return saved, "\n".join(said)


def test_login_is_remembered_without_the_password(net):
    net.add("10.0.0.5", TRAY_MAC, "Shaker")
    log_in([EMAIL, "y"])
    text = kasa_login.path().read_text()
    assert EMAIL not in text and f'"{PASSWORD}"' not in text
    assert stat.S_IMODE(kasa_login.path().stat().st_mode) == 0o600
    assert net.switched == []                        # logging in moves nothing

    shaker = KasaShaker("10.0.0.99")                 # config.yaml is out of date
    shaker.open()
    shaker.close()
    assert net.switched == [(TRAY_MAC, "off"), (TRAY_MAC, "off")]


def test_it_says_which_half_of_the_login_is_wrong(net):
    net.add("10.0.0.5", TRAY_MAC, "Shaker")
    _, said = log_in(["other@example.com", EMAIL, EMAIL.upper(), "y"], ["x", "x", PASSWORD])
    assert "different email" in said
    assert "Right email, wrong password" in said


def test_a_login_that_never_works_stops_and_saves_nothing(net):
    net.add("10.0.0.5", TRAY_MAC, "Shaker")
    with pytest.raises(LoginNeeded):
        log_in([EMAIL] * 3, ["x"] * 3)
    assert kasa_login.load() is None


def test_the_right_plug_is_picked_from_several(net):
    net.add("10.0.0.4", LAMP_MAC, "Lamp")
    net.add("10.0.0.5", TRAY_MAC, "Shaker")
    saved, said = log_in([EMAIL, "2"])
    assert "Lamp" in said and saved.mac == TRAY_MAC


@pytest.mark.parametrize("answer", ["n", ""])
def test_an_unconfirmed_plug_is_not_saved(net, answer):
    net.add("10.0.0.4", LAMP_MAC, "Lamp")
    with pytest.raises(ShakerError):
        log_in([EMAIL, answer])
    assert kasa_login.load() is None


def test_a_moved_plug_is_followed_and_its_old_address_left_alone(net):
    net.add("10.0.0.5", TRAY_MAC, "Shaker")
    log_in([EMAIL, "y"])
    net.plugs.clear()
    net.add("10.0.0.5", LAMP_MAC, "Lamp")            # the lamp got the old address
    net.add("10.0.0.8", TRAY_MAC, "Shaker")

    shaker = KasaShaker("10.0.0.5")
    shaker.open()
    shaker.close()
    assert {mac for mac, _ in net.switched} == {TRAY_MAC}
    assert kasa_login.load().host == "10.0.0.8"


def test_a_plug_that_moves_while_running_is_switched_off(net):
    net.add("10.0.0.5", TRAY_MAC, "Shaker")
    log_in([EMAIL, "y"])
    shaker = KasaShaker("10.0.0.5")
    shaker.open()
    net.plugs["10.0.0.8"] = net.plugs.pop("10.0.0.5")
    with pytest.raises(ConnectionError):
        shaker.pulses(1, 0, 0)
    net.switched.clear()
    shaker.off()
    assert net.switched == [(TRAY_MAC, "off")]
    shaker.close()


def test_a_changed_password_asks_for_a_new_login(net):
    net.add("10.0.0.5", TRAY_MAC, "Shaker")
    log_in([EMAIL, "y"])
    net.password = "Changed1"
    with pytest.raises(LoginNeeded, match="--login"):
        KasaShaker("10.0.0.5").open()


def test_before_any_login_the_error_says_what_to_do(net):
    with pytest.raises(ShakerError, match="none answered"):
        KasaShaker("10.0.0.9").open()
    net.add("10.0.0.5", TRAY_MAC, "Shaker")
    with pytest.raises(LoginNeeded, match="needs your Kasa login"):
        KasaShaker("10.0.0.5").open()
    with pytest.raises(LoginNeeded, match="HS103 at 10.0.0.5"):
        KasaShaker("10.0.0.9").open()


def test_a_damaged_login_file_is_ignored(net):
    kasa_login.path().parent.mkdir(parents=True)
    kasa_login.path().write_text("{not json")
    assert kasa_login.load() is None
