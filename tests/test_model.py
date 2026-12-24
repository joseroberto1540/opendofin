from dataclasses import replace

import numpy as np
import pytest

from opendofin.aircraft import load_aircraft
from opendofin.atmosphere import density, speed_of_sound
from opendofin.dynamics import (
    Controls, body_to_earth, derivative, euler_from_quaternion, quaternion_from_euler,
)
from opendofin.simulation import simulate
from opendofin.trim import TrimError, trim
from opendofin.units import FT, LBF, SLUG

from conftest import CRUISE


def test_atmosphere_matches_standard_values():
    assert density(0) == pytest.approx(1.2250, rel=1e-4)
    assert density(5000 * FT) == pytest.approx(0.0020482 * SLUG / FT**3, rel=1e-4)
    assert speed_of_sound(11000) == pytest.approx(295.07, rel=1e-4)
    with pytest.raises(ValueError):
        density(20000)


def test_attitude_conversions():
    angles = (0.4, -0.7, 2.5)
    quaternion = quaternion_from_euler(*angles)
    assert euler_from_quaternion(quaternion) == pytest.approx(angles)
    rotation = body_to_earth(quaternion)
    assert rotation @ rotation.T == pytest.approx(np.eye(3))
    # Pitching up raises the nose; yawing right points it east.
    assert body_to_earth(quaternion_from_euler(0, 0.1, 0))[2, 0] < 0
    assert body_to_earth(quaternion_from_euler(0, 0, 0.1))[1, 0] > 0


def test_loader_converts_units(roskam):
    assert roskam.mass == pytest.approx(82.365 * SLUG, rel=1e-4)
    assert roskam.span == pytest.approx(10.973, rel=1e-4)
    assert roskam.inertia[1, 1] == pytest.approx(1346 * 1.3558179, rel=1e-6)


def test_loader_reports_bad_files(root, tmp_path):
    text = (root / "aircraft" / "c172_roskam.toml").read_text(encoding="utf-8")
    for old, new, message in (
        ("Cm_q = -12.4", "", "missing derivative Cm_q"),
        ("Cm_q = -12.4", "Cm_q = -12.4\nCmq = 1.0", "unknown derivatives: Cmq"),
        ('units = "english"', 'units = "imperial"', "units must be"),
        ("weight_lb", "weight", "missing key 'weight_lb'"),
    ):
        assert old in text
        file = tmp_path / "bad.toml"
        file.write_text(text.replace(old, new), encoding="utf-8")
        with pytest.raises(ValueError, match=message):
            load_aircraft(file)


def test_trim_balances_every_axis(aircraft):
    point = trim(aircraft, 180 * FT, CRUISE[1], climb_angle=np.radians(1))
    rates = derivative(aircraft, point.state, point.controls)
    assert np.abs(rates[3:]).max() < 1e-8
    assert -rates[2] == pytest.approx(180 * FT * np.sin(np.radians(1)))


def test_trim_matches_reference_conditions(root, cruise):
    # Roskam: CD1 = 0.032 at the cruise point, so thrust = drag = CD1 q S.
    power = 0.032 * 49.6 * 174 * LBF * CRUISE[0]
    assert cruise.controls.throttle * 160 * 0.8 * 745.7 == pytest.approx(power, rel=0.01)
    assert cruise.alpha == pytest.approx(0, abs=1e-3)
    # AVL trimmed the same condition at 0.886 deg with 1.10 deg of elevator.
    avl = trim(load_aircraft(root / "aircraft" / "c172_avl.toml"), *CRUISE)
    assert np.degrees(avl.alpha) == pytest.approx(0.886, abs=0.02)
    assert np.degrees(avl.controls.elevator) == pytest.approx(1.10, abs=0.02)


def test_trim_refuses_impossible_conditions(roskam):
    with pytest.raises(TrimError, match="throttle"):
        trim(roskam, 300 * FT, 5000 * FT)
    with pytest.raises(TrimError, match="alpha"):
        trim(roskam, 80 * FT, 5000 * FT)


def test_controls_are_limited(roskam):
    limited = Controls(elevator=1.0, aileron=-1.0, rudder=1.0, throttle=2.0).limited(roskam)
    deflections = np.degrees([limited.elevator, limited.aileron, limited.rudder])
    assert deflections == pytest.approx([23, -17.5, 17 + 44 / 60], abs=1e-3)
    assert limited.throttle == 1.0


def test_torque_free_motion_conserves_energy_and_momentum(roskam):
    """With no lift, drag or moments, only gravity acts and the body tumbles."""
    aero = replace(roskam.aero, derivatives=dict.fromkeys(roskam.aero.derivatives, 0.0),
                   CL_ref=0.0, Cm_ref=0.0, CD0=0.0)
    inertia = roskam.inertia.copy()
    inertia[0, 2] = inertia[2, 0] = -200.0
    body = replace(roskam, aero=aero, inertia=inertia)
    state = np.zeros(13)
    state[2], state[3], state[6] = -3000.0, 60.0, 1.0
    state[10:13] = 0.3, 0.8, -0.2
    result = simulate(body, state, lambda t: Controls(), 5.0)

    first, last = result.states[0], result.states[-1]
    momentum = [body_to_earth(x[6:10]) @ inertia @ x[10:13] for x in (first, last)]
    assert momentum[1] == pytest.approx(momentum[0], rel=1e-6)
    spin = [x[10:13] @ inertia @ x[10:13] for x in (first, last)]
    assert spin[1] == pytest.approx(spin[0], rel=1e-6)
    fall = last[2] - first[2]
    assert fall == pytest.approx(0.5 * 9.80665 * 25, rel=1e-6)
    assert last[0] == pytest.approx(300.0, rel=1e-6)
