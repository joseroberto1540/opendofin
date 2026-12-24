"""Time responses of the nonlinear simulator."""

from dataclasses import replace

import numpy as np
import pytest
from scipy.signal import lsim

from opendofin.cli import main
from opendofin.scenario import load_scenario
from opendofin.simulation import COLUMNS, simulate
from opendofin.trim import trim
from opendofin.units import FT

from conftest import CRUISE
from roskam_reference import NUMERATORS, transfer_function

SMALL = np.radians(0.05)


def test_trimmed_flight_stays_trimmed(aircraft):
    point = trim(aircraft, *CRUISE)
    table = simulate(aircraft, point.state, lambda t: point.controls, 30.0).table
    assert np.ptp(table["altitude_m"]) < 1e-3
    assert np.ptp(table["airspeed_mps"]) < 1e-4
    assert np.ptp(table["phi_deg"]) < 1e-6


# Lateral responses must agree closely. The longitudinal ones are allowed more:
# a parabolic polar replaces Roskam's constant CD_alpha and density varies.
@pytest.mark.parametrize("control, duration, end, tolerance", [
    ("elevator", 5.0, np.inf, 0.015),
    ("elevator", 60.0, np.inf, 0.05),
    ("aileron", 20.0, 1.0, 0.005),
    ("rudder", 20.0, 1.0, 0.005),
])
def test_small_inputs_match_roskam_transfer_functions(
        roskam, cruise, control, duration, end, tolerance):
    def active(t):
        return t < end - 1e-9

    def controls(t):
        trimmed = getattr(cruise.controls, control)
        return replace(cruise.controls, **{control: trimmed + SMALL * active(t)})

    result = simulate(roskam, cruise.state, controls, duration)
    output = {name: np.radians(result.table[f"{name}_deg"])
              for name in ("alpha", "beta", "phi", "theta", "psi")}
    output["alpha"] = output["alpha"] - cruise.alpha
    output["theta"] = output["theta"] - cruise.theta
    output["u"] = (result.states[:, 3] - cruise.state[3]) / FT

    signal = SMALL * active(result.time)
    for name in [out for out, used in NUMERATORS if used == control]:
        _, expected, _ = lsim(transfer_function(name, control), signal, result.time,
                              interp=False)
        error = np.abs(output[name] - expected).max() / np.abs(expected).max()
        assert error < tolerance, f"{name}/{control}: {error:.4f}"


def test_halving_the_step_does_not_change_the_result(roskam, cruise):
    controls = replace(cruise.controls, elevator=np.radians(-2), aileron=np.radians(1))
    coarse, fine = (simulate(roskam, cruise.state, lambda t: controls, 5.0, step).states[-1]
                    for step in (0.02, 0.01))
    assert coarse == pytest.approx(fine, rel=1e-6, abs=1e-6)


def test_leaving_the_linear_range_is_reported(roskam, cruise):
    pull = replace(cruise.controls, elevator=np.radians(-25))
    result = simulate(roskam, cruise.state, lambda t: pull, 2.0)
    assert any("stall is not modelled" in text for text in result.warnings)


def test_scenario_inputs_switch_on_time(root):
    scenario = load_scenario(root / "scenarios" / "rudder_pulse.toml")
    _, result = replace(scenario, duration=3.0).run()
    active = result.time[result.table["rudder_deg"] > 0.5]
    assert active[0] == pytest.approx(1.0)
    assert active[-1] == pytest.approx(1.99)


def test_command_line(root, tmp_path, capsys):
    scenario = tmp_path / "short.toml"
    text = (root / "scenarios" / "aileron_pulse_avl.toml").read_text(encoding="utf-8")
    text = text.replace("30.0", "3.0").replace(
        "../aircraft", (root / "aircraft").as_posix())
    scenario.write_text(text, encoding="utf-8")
    assert main(["simulate", str(scenario), "--out", str(tmp_path)]) == 0
    assert (tmp_path / "short.csv").read_text(encoding="utf-8").splitlines()[0] == ",".join(COLUMNS)
    assert (tmp_path / "short.png").stat().st_size > 10_000

    c172 = str(root / "aircraft" / "c172_avl.toml")
    assert main(["trim", c172, "--airspeed", "220.1", "--altitude", "5000"]) == 0
    assert main(["trim", c172, "--airspeed", "400", "--altitude", "5000"]) == 1
    assert "throttle" in capsys.readouterr().err
