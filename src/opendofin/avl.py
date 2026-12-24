"""Reader for the stability-derivative file written by AVL (OPER menu, ST).

AVL prints derivatives in stability axes, X forward and Z down, so the signs of
the moments and rates already match the simulator. Control derivatives are
printed per degree of deflection and are converted here to per radian.
"""

import re
from dataclasses import dataclass
from pathlib import Path

from .units import DEG

_NUMBER = r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[EeDd][-+]?\d+)?"
_PAIR = re.compile(rf"([A-Za-z][\w'/]*)\s*=\s*({_NUMBER})")
_CONTROL = re.compile(r"(\S+)\s+d0*(\d+)\b")
_CONTROL_DERIVATIVE = re.compile(r"(CL|CY|CD|Cl|Cm|Cn)d0*(\d+)$")

_STATE_SUFFIX = {
    "a": "alpha", "b": "beta", "p": "p", "q": "q", "r": "r",
}
_REQUIRED = ("Alpha", "Mach", "CLtot", "Cmtot", "Sref", "Cref", "Bref", "Xref")


@dataclass(frozen=True)
class AvlResult:
    """One trimmed AVL run. Lengths are in the units of the AVL geometry."""

    totals: dict[str, float]
    deflections: dict[str, float]  # rad, by AVL control name
    derivatives: dict[str, float]  # per rad, e.g. "CL_alpha", "Cm_elevator"
    neutral_point: float | None

    @property
    def alpha(self) -> float:
        return self.totals["Alpha"] * DEG

    @property
    def static_margin(self) -> float | None:
        """(Xnp - Xref) / Cref, positive when stable."""
        if self.neutral_point is None:
            return None
        return (self.neutral_point - self.totals["Xref"]) / self.totals["Cref"]


def read_stability_file(path: str | Path) -> AvlResult:
    """Parse an AVL ST file. Raises ValueError if it is not a complete one."""
    text = Path(path).read_text(encoding="utf-8", errors="replace")
    head, marker, tail = text.partition("Stability-axis derivatives")
    if not marker:
        raise ValueError(f"{path}: no 'Stability-axis derivatives' block (use ST in AVL)")

    controls = {}
    for line in tail.splitlines():
        if "=" not in line:
            controls.update({int(n): name for name, n in _CONTROL.findall(line)})

    totals = {name: _to_float(value) for name, value in _PAIR.findall(head)}
    missing = [name for name in _REQUIRED if name not in totals]
    if missing:
        raise ValueError(f"{path}: missing {', '.join(missing)}")

    derivatives = {}
    neutral_point = None
    # AVL ends with a spiral-stability line, "Clb Cnr / Clr Cnb = x", which is not
    # a derivative. Table rows carry a "|"; the neutral point is read by name.
    rows = "\n".join(line for line in tail.splitlines() if "|" in line or "Xnp" in line)
    for name, value in _PAIR.findall(rows):
        number = _to_float(value)
        if name == "Xnp":
            neutral_point = number
        elif match := _CONTROL_DERIVATIVE.match(name):
            control = controls[int(match[2])]
            derivatives[f"{match[1]}_{control}"] = number / DEG
        elif len(name) == 3 and name[:2] in ("CL", "CY", "CD", "Cl", "Cm", "Cn"):
            if name[2] in _STATE_SUFFIX:
                derivatives[f"{name[:2]}_{_STATE_SUFFIX[name[2]]}"] = number
    absent = [
        f"{c}_{s}" for c in ("CL", "CY", "CD", "Cl", "Cm", "Cn")
        for s in _STATE_SUFFIX.values() if f"{c}_{s}" not in derivatives
    ]
    if absent:
        raise ValueError(f"{path}: missing derivatives {', '.join(absent)}")

    deflections = {name: totals[name] * DEG for name in controls.values() if name in totals}
    return AvlResult(totals, deflections, derivatives, neutral_point)


def _to_float(text: str) -> float:
    return float(text.replace("D", "E").replace("d", "e"))
