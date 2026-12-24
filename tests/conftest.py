import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import types

import pytest


@pytest.fixture(autouse=True)
def no_real_login(tmp_path, monkeypatch):
    """Never read or write the login of the machine the tests run on."""
    monkeypatch.setenv("AUTOSORT_SHAKER_LOGIN", str(tmp_path / "login" / "shaker.json"))
    monkeypatch.delenv("KASA_USERNAME", raising=False)
    monkeypatch.delenv("KASA_PASSWORD", raising=False)


@pytest.fixture
def fake_kasa(monkeypatch):
    """A stand-in python-kasa package. Tests add the calls they need to it."""
    class KasaException(Exception):
        pass

    class AuthenticationError(KasaException):
        pass

    module = types.SimpleNamespace(KasaException=KasaException,
                                   AuthenticationError=AuthenticationError)
    monkeypatch.setitem(sys.modules, "kasa", module)
    return module
