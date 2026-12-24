"""Aircraft definition and its TOML loader."""

import tomllib
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .avl import read_stability_file
from .units import DEG, FT, G0, HP, LBF, SLUG_FT2

CONTROLS = ("elevator", "aileron", "rudder")

# Derivatives used by the aerodynamic model. Rates are normalised as pb/2V,
# qc/2V, rb/2V and alphadot*c/2V. All per radian, stability axes.
DERIVATIVES = (
    "CL_alpha", "CL_alphadot", "CL_q", "CL_elevator",
    "Cm_alpha", "Cm_alphadot", "Cm_q", "Cm_elevator",
    "CY_beta", "CY_p", "CY_r", "CY_aileron", "CY_rudder",
    "Cl_beta", "Cl_p", "Cl_r", "Cl_aileron", "Cl_rudder",
    "Cn_beta", "Cn_p", "Cn_r", "Cn_aileron", "Cn_rudder",
)
_MAY_BE_OMITTED = {"CL_alphadot", "Cm_alphadot"}


@dataclass(frozen=True)
class Aero:
    """Linear aerodynamics about a reference point, with a parabolic drag polar."""

    derivatives: dict[str, float]
    CL_ref: float
    Cm_ref: float
    alpha_ref: float
    elevator_ref: float
    CD0: float
    K: float
    alpha_range: tuple[float, float]


@dataclass(frozen=True)
class Aircraft:
    """Aircraft data in SI units and radians."""

    name: str
    mass: float
    inertia: np.ndarray
    area: float
    chord: float
    span: float
    aero: Aero
    max_thrust_power: float  # shaft power times propeller efficiency, W
    limits: dict[str, tuple[float, float]] = field(default_factory=dict)


def load_aircraft(path: str | Path) -> Aircraft:
    """Load an aircraft TOML file. AVL paths are relative to that file."""
    path = Path(path)
    with path.open("rb") as stream:
        data = tomllib.load(stream)
    try:
        return _build(data, path.parent)
    except KeyError as error:
        raise ValueError(f"{path}: missing key {error}") from None


def _build(data: dict, folder: Path) -> Aircraft:
    units = data["units"]
    if units == "english":  # ft, lbf, slug ft2, hp
        length, mass, inertia, power = FT, LBF / G0, SLUG_FT2, HP
        mass_key, power_key = "weight_lb", "shaft_power_hp"
    elif units == "si":  # m, kg, kg m2, W
        length = mass = inertia = power = 1.0
        mass_key, power_key = "mass_kg", "shaft_power_w"
    else:
        raise ValueError(f"units must be 'english' or 'si', not {units!r}")

    geometry, inertial, engine = data["geometry"], data["mass"], data["propulsion"]
    ixx, iyy, izz = (inertial[k] * inertia for k in ("Ixx", "Iyy", "Izz"))
    ixz = inertial.get("Ixz", 0.0) * inertia
    tensor = np.array([[ixx, 0.0, -ixz], [0.0, iyy, 0.0], [-ixz, 0.0, izz]])
    if np.any(np.linalg.eigvalsh(tensor) <= 0.0):
        raise ValueError("inertia tensor is not positive definite")

    return Aircraft(
        name=data["name"],
        mass=inertial[mass_key] * mass,
        inertia=tensor,
        area=geometry["area"] * length**2,
        chord=geometry["chord"] * length,
        span=geometry["span"] * length,
        aero=_build_aero(data["aero"], geometry, folder),
        max_thrust_power=engine[power_key] * power * engine["efficiency"],
        limits={k: _range(data["limits_deg"][k]) for k in CONTROLS},
    )


def _build_aero(aero: dict, geometry: dict, folder: Path) -> Aero:
    derivatives = dict(aero.get("derivatives", {}))
    if "avl_file" in aero:
        file = folder / aero["avl_file"]
        avl = read_stability_file(file)
        for key, label in (("area", "Sref"), ("chord", "Cref"), ("span", "Bref")):
            if abs(avl.totals[label] / geometry[key] - 1.0) > 1e-3:
                raise ValueError(f"{file}: {label} differs from geometry.{key}")
        # Values given in the TOML file complete or replace the AVL ones.
        derivatives = {**avl.derivatives, **derivatives}
        reference = {
            "CL": avl.totals["CLtot"], "Cm": avl.totals["Cmtot"],
            "alpha": avl.alpha, "elevator": avl.deflections["elevator"],
        }
    else:
        point = aero["reference"]
        reference = {
            "CL": point["CL"], "Cm": point["Cm"],
            "alpha": point["alpha_deg"] * DEG, "elevator": point["elevator_deg"] * DEG,
        }
        unknown = set(derivatives) - set(DERIVATIVES)
        if unknown:
            raise ValueError(f"unknown derivatives: {', '.join(sorted(unknown))}")

    selected = {}
    for name in DERIVATIVES:
        if name not in derivatives and name not in _MAY_BE_OMITTED:
            raise ValueError(f"missing derivative {name}")
        selected[name] = float(derivatives.get(name, 0.0))
    return Aero(
        derivatives=selected,
        CL_ref=reference["CL"], Cm_ref=reference["Cm"],
        alpha_ref=reference["alpha"], elevator_ref=reference["elevator"],
        CD0=aero["CD0"], K=aero["K"],
        alpha_range=_range(aero["alpha_range_deg"]),
    )


def _range(pair) -> tuple[float, float]:
    low, high = pair
    if low >= high:
        raise ValueError(f"invalid range {pair}")
    return low * DEG, high * DEG
