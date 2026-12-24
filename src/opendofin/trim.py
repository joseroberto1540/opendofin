"""Steady, straight, wings-level trim."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import root

from .aircraft import Aircraft
from .dynamics import Controls, derivative, quaternion_from_euler


class TrimError(ValueError):
    """No steady flight condition within the limits of the aircraft model."""


@dataclass(frozen=True)
class TrimPoint:
    state: np.ndarray
    controls: Controls
    alpha: float
    theta: float
    residual: float  # largest remaining acceleration, m/s2 or rad/s2


def trim(aircraft: Aircraft, airspeed: float, altitude: float,
         climb_angle: float = 0.0) -> TrimPoint:
    """Find alpha, elevator and throttle for steady flight (SI, radians)."""
    if airspeed <= 0.0:
        raise ValueError("airspeed must be positive")

    def build(unknowns):
        alpha, elevator, throttle = unknowns
        theta = alpha + climb_angle
        state = np.zeros(13)
        state[2] = -altitude
        state[3:6] = airspeed * np.cos(alpha), 0.0, airspeed * np.sin(alpha)
        state[6:10] = quaternion_from_euler(0.0, theta, 0.0)
        return state, Controls(elevator=elevator, throttle=throttle)

    def residual(unknowns):
        rate = derivative(aircraft, *build(unknowns))
        return rate[[3, 5, 11]]

    aero = aircraft.aero
    solution = root(residual, [aero.alpha_ref, aero.elevator_ref, 0.5], tol=1e-12)
    error = float(np.max(np.abs(residual(solution.x))))
    if error > 1e-8:
        raise TrimError(f"trim did not converge: {solution.message}")

    alpha, elevator, throttle = map(float, solution.x)
    low, high = aero.alpha_range
    if not low <= alpha <= high:
        raise TrimError(f"trim needs alpha = {np.degrees(alpha):.1f} deg, "
                        "outside the range of the linear aerodynamic model")
    low, high = aircraft.limits["elevator"]
    if not low <= elevator <= high:
        raise TrimError(f"trim needs elevator = {np.degrees(elevator):.1f} deg, "
                        "outside its limits")
    if not 0.0 <= throttle <= 1.0:
        raise TrimError(f"trim needs throttle = {throttle:.2f}, outside 0 to 1")
    state, controls = build(solution.x)
    return TrimPoint(state, controls, alpha, alpha + climb_angle, error)
