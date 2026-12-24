"""Static time-history figure of a simulation."""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from .simulation import SimulationResult  # noqa: E402

SERIES = ("#257de0", "#f47230", "#00b894")
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"

PANELS = (
    ("Airspeed [m/s]", (("airspeed_mps", "V"),)),
    ("Altitude [m]", (("altitude_m", "h"),)),
    ("Flow angles [deg]", (("alpha_deg", "alpha"), ("beta_deg", "beta"))),
    ("Attitude [deg]", (("phi_deg", "roll"), ("theta_deg", "pitch"), ("psi_deg", "yaw"))),
    ("Body rates [deg/s]", (("p_dps", "p"), ("q_dps", "q"), ("r_dps", "r"))),
    ("Control surfaces [deg]",
     (("elevator_deg", "elevator"), ("aileron_deg", "aileron"), ("rudder_deg", "rudder"))),
)


def plot_history(result: SimulationResult, title: str, path: str | Path) -> None:
    """Write one figure with six panels that share the time axis."""
    figure, axes = plt.subplots(3, 2, figsize=(11, 9), sharex=True, layout="constrained")
    for axis, (label, series) in zip(axes.flat, PANELS, strict=True):
        spans = []
        for color, (key, name) in zip(SERIES, series):
            values = result.table[key]
            spans += [values.min(), values.max()]
            axis.plot(result.time, values, color=color, linewidth=2, label=name)
        low, high = min(spans), max(spans)
        # Keep numerical noise about a constant from filling the panel.
        margin = max(0.08 * (high - low), 0.5)
        axis.set_ylim(low - margin, high + margin)
        axis.ticklabel_format(axis="y", useOffset=False)
        axis.set_title(label, loc="left", fontsize=11, color=INK)
        axis.grid(color=GRID, linewidth=0.8)
        axis.set_axisbelow(True)
        axis.tick_params(colors=MUTED, length=0)
        axis.spines[["top", "right", "left"]].set_visible(False)
        axis.spines["bottom"].set_color(GRID)
        axis.margins(x=0)
        if len(series) > 1:
            axis.legend(frameon=False, ncols=3, fontsize=9, labelcolor=MUTED,
                        loc="lower right", bbox_to_anchor=(1.0, 0.99), borderaxespad=0)
    for axis in axes[-1]:
        axis.set_xlabel("Time [s]", color=MUTED)
    figure.suptitle(title, x=0.01, ha="left", fontsize=14, color=INK)
    figure.savefig(path, dpi=150)
    plt.close(figure)
