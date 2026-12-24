from pathlib import Path

import pytest

from opendofin.aircraft import load_aircraft
from opendofin.trim import trim
from opendofin.units import FT

ROOT = Path(__file__).resolve().parents[1]
CRUISE = (220.1 * FT, 5000 * FT)


@pytest.fixture(scope="session")
def root():
    return ROOT


@pytest.fixture(scope="session", params=["c172_roskam", "c172_avl"])
def aircraft(request):
    return load_aircraft(ROOT / "aircraft" / f"{request.param}.toml")


@pytest.fixture(scope="session")
def roskam():
    return load_aircraft(ROOT / "aircraft" / "c172_roskam.toml")


@pytest.fixture(scope="session")
def cruise(roskam):
    return trim(roskam, *CRUISE)
