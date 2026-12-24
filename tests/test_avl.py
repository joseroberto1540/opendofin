import math

import pytest

from opendofin.avl import read_stability_file

RESULTS = "data/avl/results"

# Values published in the coursework report, Tables 7 and 9, per radian.
REPORT = {
    "wing_tail": {
        "CL_alpha": 5.202, "Cm_alpha": -1.397, "CL_q": 9.118, "Cm_q": -13.94,
        "CL_elevator": 0.528, "Cm_elevator": -1.501, "Cl_beta": -0.0295,
        "Cn_beta": 0.1029, "Cl_p": -0.500, "Cn_r": -0.1056, "Cl_aileron": 0.328,
        "Cn_aileron": -0.0115, "Cn_rudder": -0.0674,
    },
    "wing_tail_fuselage": {
        "CL_alpha": 5.379, "Cm_alpha": -1.226, "CL_q": 8.930, "Cm_q": -14.66,
        "CL_elevator": 0.521, "Cm_elevator": -1.482, "Cl_beta": -0.0506,
        "Cn_beta": 0.0475, "Cl_p": -0.499, "Cn_r": -0.0916, "Cl_aileron": 0.329,
        "Cn_aileron": -0.0120, "Cn_rudder": -0.0652,
    },
}
STATIC_MARGIN = {"wing_tail": 0.269, "wing_tail_fuselage": 0.228}


@pytest.mark.parametrize("model", REPORT)
def test_cruise_file_matches_report(root, model):
    result = read_stability_file(root / RESULTS / f"c172_{model}_cruise.st")
    for name, expected in REPORT[model].items():
        assert result.derivatives[name] == pytest.approx(expected, rel=0.01), name
    assert result.static_margin == pytest.approx(STATIC_MARGIN[model], abs=1e-3)
    assert result.totals["CLtot"] == pytest.approx(0.307)


def test_deflections_are_radians(root):
    result = read_stability_file(root / RESULTS / "c172_wing_tail_fuselage_climb.st")
    assert result.deflections["elevator"] == pytest.approx(math.radians(-3.53989))
    assert result.derivatives["Cl_aileron"] > 0
    assert result.derivatives["Cm_elevator"] < 0
    assert result.derivatives["Cn_rudder"] < 0


def test_rejects_other_files_and_truncated_files(root, tmp_path):
    with pytest.raises(ValueError, match="Stability-axis"):
        read_stability_file(root / RESULTS / "c172_wing_tail_cruise.sys")
    text = (root / RESULTS / "c172_wing_tail_cruise.st").read_text(encoding="utf-8")
    cut = tmp_path / "cut.st"
    cut.write_text(text[: text.index("roll rate")], encoding="utf-8")
    with pytest.raises(ValueError, match="missing derivatives"):
        read_stability_file(cut)
