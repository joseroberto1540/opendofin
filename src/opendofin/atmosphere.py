"""International Standard Atmosphere, troposphere only (up to 11 km)."""

from .units import G0

T0 = 288.15
P0 = 101325.0
LAPSE = 0.0065
R_AIR = 287.05287
GAMMA = 1.4
H_MIN = -1000.0
H_MAX = 11000.0


def density(altitude: float) -> float:
    """Air density [kg/m3] at a geopotential altitude [m]."""
    return _pressure(altitude) / (R_AIR * _temperature(altitude))


def speed_of_sound(altitude: float) -> float:
    """Speed of sound [m/s] at a geopotential altitude [m]."""
    return (GAMMA * R_AIR * _temperature(altitude)) ** 0.5


def _temperature(altitude: float) -> float:
    if not H_MIN <= altitude <= H_MAX:
        raise ValueError(f"altitude {altitude:.0f} m is outside the model range")
    return T0 - LAPSE * altitude


def _pressure(altitude: float) -> float:
    return P0 * (_temperature(altitude) / T0) ** (G0 / (LAPSE * R_AIR))
