"""Nonlinear rigid-body equations of motion over a flat, non-rotating Earth.

State vector (SI, radians):
    0:3   position north, east, down
    3:6   velocity u, v, w in body axes
    6:10  attitude quaternion (scalar first), body to Earth
    10:13 angular rates p, q, r in body axes

There is no wind, so inertial and aerodynamic velocity are the same.
"""

from dataclasses import dataclass, replace

import numpy as np

from .aircraft import Aircraft
from .atmosphere import density
from .units import G0

MIN_AIRSPEED = 1.0  # m/s; the model has no meaning near zero airspeed


@dataclass(frozen=True)
class Controls:
    """Deflections in rad and throttle from 0 to 1.

    Positive elevator is trailing edge down, positive aileron rolls right,
    positive rudder is trailing edge left (yaws left).
    """

    elevator: float = 0.0
    aileron: float = 0.0
    rudder: float = 0.0
    throttle: float = 0.0

    def limited(self, aircraft: Aircraft) -> "Controls":
        clipped = {
            name: min(max(getattr(self, name), low), high)
            for name, (low, high) in aircraft.limits.items()
        }
        return replace(self, throttle=min(max(self.throttle, 0.0), 1.0), **clipped)


def quaternion_from_euler(phi: float, theta: float, psi: float) -> np.ndarray:
    cr, sr = np.cos(phi / 2), np.sin(phi / 2)
    cp, sp = np.cos(theta / 2), np.sin(theta / 2)
    cy, sy = np.cos(psi / 2), np.sin(psi / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def euler_from_quaternion(quaternion: np.ndarray) -> tuple[float, float, float]:
    """Roll, pitch and yaw [rad]."""
    w, x, y, z = quaternion
    phi = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    theta = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    psi = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return phi, theta, psi


def body_to_earth(quaternion: np.ndarray) -> np.ndarray:
    w, x, y, z = quaternion
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def air_data(velocity: np.ndarray) -> tuple[float, float, float]:
    """True airspeed [m/s], angle of attack and sideslip [rad]."""
    u, v, w = velocity
    airspeed = float(np.sqrt(u * u + v * v + w * w))
    if airspeed < MIN_AIRSPEED:
        raise ValueError("airspeed is too low for the aerodynamic model")
    return airspeed, float(np.arctan2(w, u)), float(np.arcsin(v / airspeed))


def thrust(aircraft: Aircraft, airspeed: float, throttle: float) -> float:
    """Constant-power propeller: T = throttle * efficiency * P / V [N].

    It gives CT_xu = -3 CT_x, the relation in the reference Cessna 172 data. It
    overestimates static thrust and does not model power loss with altitude.
    """
    return throttle * aircraft.max_thrust_power / airspeed


def derivative(aircraft: Aircraft, state: np.ndarray, controls: Controls) -> np.ndarray:
    """Time derivative of the state vector."""
    velocity, quaternion, rates = state[3:6], state[6:10], state[10:13]
    airspeed, alpha, beta = air_data(velocity)
    aero, d = aircraft.aero, aircraft.aero.derivatives
    ca, sa = np.cos(alpha), np.sin(alpha)
    stability_to_body = np.array([[ca, 0.0, -sa], [0.0, 1.0, 0.0], [sa, 0.0, ca]])

    qs = 0.5 * density(-state[2]) * airspeed**2 * aircraft.area
    span_time = aircraft.span / (2 * airspeed)
    chord_time = aircraft.chord / (2 * airspeed)
    p_s, q, r_s = stability_to_body.T @ rates
    p_hat, q_hat, r_hat = p_s * span_time, q * chord_time, r_s * span_time
    d_alpha = alpha - aero.alpha_ref
    d_elevator = controls.elevator - aero.elevator_ref

    # Forces without the alpha-dot terms, which depend on the acceleration itself.
    lift = (aero.CL_ref + d["CL_alpha"] * d_alpha + d["CL_q"] * q_hat
            + d["CL_elevator"] * d_elevator)
    drag = aero.CD0 + aero.K * lift**2
    side = (d["CY_beta"] * beta + d["CY_p"] * p_hat + d["CY_r"] * r_hat
            + d["CY_aileron"] * controls.aileron + d["CY_rudder"] * controls.rudder)
    force = qs * (stability_to_body @ np.array([-drag, side, -lift]))
    force[0] += thrust(aircraft, airspeed, controls.throttle)

    rotation = body_to_earth(quaternion)
    acceleration = (force / aircraft.mass + G0 * rotation[2]
                    - np.cross(rates, velocity))

    # Lift from alpha-dot is normal to the airflow, so alpha-dot has a closed form.
    u, _, w = velocity
    v_xz2 = u * u + w * w
    lift_rate = qs * d["CL_alphadot"] * chord_time / aircraft.mass
    alpha_dot = ((u * acceleration[2] - w * acceleration[0]) / v_xz2
                 / (1 + lift_rate / np.sqrt(v_xz2)))
    acceleration += lift_rate * alpha_dot * np.array([sa, 0.0, -ca])

    roll = (d["Cl_beta"] * beta + d["Cl_p"] * p_hat + d["Cl_r"] * r_hat
            + d["Cl_aileron"] * controls.aileron + d["Cl_rudder"] * controls.rudder)
    pitch = (aero.Cm_ref + d["Cm_alpha"] * d_alpha + d["Cm_q"] * q_hat
             + d["Cm_alphadot"] * alpha_dot * chord_time
             + d["Cm_elevator"] * d_elevator)
    yaw = (d["Cn_beta"] * beta + d["Cn_p"] * p_hat + d["Cn_r"] * r_hat
           + d["Cn_aileron"] * controls.aileron + d["Cn_rudder"] * controls.rudder)
    moment = qs * (stability_to_body @ np.array(
        [aircraft.span * roll, aircraft.chord * pitch, aircraft.span * yaw]))
    angular = np.linalg.solve(
        aircraft.inertia, moment - np.cross(rates, aircraft.inertia @ rates))

    p, q, r = rates
    e0, e1, e2, e3 = quaternion
    quaternion_dot = 0.5 * np.array([
        -e1 * p - e2 * q - e3 * r,
        e0 * p + e2 * r - e3 * q,
        e0 * q - e1 * r + e3 * p,
        e0 * r + e1 * q - e2 * p,
    ])
    return np.concatenate((rotation @ velocity, acceleration, quaternion_dot, angular))
