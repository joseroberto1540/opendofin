"""Time integration and simulation output."""

import csv
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .aircraft import Aircraft
from .dynamics import Controls, air_data, derivative, euler_from_quaternion

COLUMNS = (
    "time_s", "north_m", "east_m", "altitude_m", "airspeed_mps", "alpha_deg",
    "beta_deg", "phi_deg", "theta_deg", "psi_deg", "p_dps", "q_dps", "r_dps",
    "elevator_deg", "aileron_deg", "rudder_deg", "throttle",
)


@dataclass(frozen=True)
class SimulationResult:
    time: np.ndarray
    states: np.ndarray
    table: dict[str, np.ndarray]  # keys in COLUMNS
    warnings: list[str]

    def write_csv(self, path: str | Path) -> None:
        with Path(path).open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(COLUMNS)
            writer.writerows(zip(*(
                [f"{value:.8g}" for value in self.table[name]] for name in COLUMNS)))


def simulate(aircraft: Aircraft, state: np.ndarray,
             controls: Callable[[float], Controls], duration: float,
             step: float = 0.01) -> SimulationResult:
    """Integrate with fixed-step RK4. Controls are clipped to the aircraft limits.

    Controls are sampled at the start of each step and held through it, so a
    step input at a multiple of `step` starts exactly on time.
    """
    if duration <= 0.0 or step <= 0.0:
        raise ValueError("duration and step must be positive")
    count = round(duration / step)
    if count < 1 or abs(count * step - duration) > 1e-9 * max(1.0, duration):
        raise ValueError("duration must be a multiple of step")

    time = np.arange(count + 1) * step
    states = np.empty((count + 1, 13))
    states[0] = state
    inputs = [controls(t).limited(aircraft) for t in time]
    for i in range(count):
        x, u = states[i], inputs[i]
        k1 = derivative(aircraft, x, u)
        k2 = derivative(aircraft, x + 0.5 * step * k1, u)
        k3 = derivative(aircraft, x + 0.5 * step * k2, u)
        k4 = derivative(aircraft, x + step * k3, u)
        following = x + step / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        if not np.all(np.isfinite(following)):
            raise FloatingPointError(f"simulation diverged at t = {time[i]:.2f} s")
        following[6:10] /= np.linalg.norm(following[6:10])
        states[i + 1] = following

    table = _tabulate(time, states, inputs)
    return SimulationResult(time, states, table, _check(aircraft, table))


def _tabulate(time, states, inputs) -> dict[str, np.ndarray]:
    air = np.array([air_data(x[3:6]) for x in states])
    euler = np.array([euler_from_quaternion(x[6:10]) for x in states])
    euler[:, 2] = np.unwrap(euler[:, 2])
    values = [
        time, states[:, 0], states[:, 1], -states[:, 2], air[:, 0],
        *np.degrees(air[:, 1:]).T, *np.degrees(euler).T,
        *np.degrees(states[:, 10:13]).T,
        *(np.degrees([getattr(u, n) for u in inputs])
          for n in ("elevator", "aileron", "rudder")),
        np.array([u.throttle for u in inputs]),
    ]
    return dict(zip(COLUMNS, values, strict=True))


def _check(aircraft: Aircraft, table: dict[str, np.ndarray]) -> list[str]:
    warnings = []
    low, high = np.degrees(aircraft.aero.alpha_range)
    outside = (table["alpha_deg"] < low) | (table["alpha_deg"] > high)
    if outside.any():
        first = table["time_s"][np.argmax(outside)]
        warnings.append(f"alpha left the valid range [{low:g}, {high:g}] deg at "
                        f"t = {first:.2f} s; stall is not modelled")
    if table["altitude_m"].min() < 0.0:
        warnings.append("the aircraft went below zero altitude; there is no ground model")
    return warnings
