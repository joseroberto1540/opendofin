"""Cessna 172 cruise transfer functions from Roskam, Appendix B, Table B1.

Used as an independent linear reference: they were not computed by this code.
Inputs in rad; outputs in rad, except u in ft/s.
"""

import numpy as np


def _expand(gain, *factors):
    """Multiply factors given in descending powers of s."""
    result = np.array([gain])
    for factor in factors:
        result = np.convolve(result, factor)
    return result


LONGITUDINAL_DENOMINATOR = _expand(222.06, [1, 8.8994, 27.780], [1, 0.0441, 0.0293])
LATERAL_DENOMINATOR = _expand(220.08, [1, 0], [1, 13.013], [1, 0.0179], [1, 1.3405, 10.529])

NUMERATORS = {
    ("alpha", "elevator"): _expand(-44.985, [1, 173.23], [1, 0.0454, 0.0424]),
    ("u", "elevator"): _expand(-875.36, [1, -114.79], [1, 4.9602]),
    ("theta", "elevator"): _expand(-7713.2, [1, 1.9982], [1, 0.0589]),
    ("beta", "aileron"): _expand(696.43, [1, 0], [1, 25.552], [1, 0.1508]),
    ("beta", "rudder"): _expand(19.563, [1, 0], [1, -0.0172], [1, 114.40], [1, 13.295]),
    ("phi", "aileron"): _expand(16517, [1, 0], [1, 1.3001, 8.0389]),
    ("phi", "rudder"): _expand(1060.2, [1, 0], [1, -9.4949], [1, 5.8106]),
    ("psi", "aileron"): _expand(-750.84, [1, -0.9773], [1, 20.790], [1, 1.2479]),
    ("psi", "rudder"): _expand(-2242.1, [1, 13.178], [1, 0.0720, 0.2865]),
}


def transfer_function(output, control):
    denominator = (LONGITUDINAL_DENOMINATOR if control == "elevator"
                   else LATERAL_DENOMINATOR)
    return NUMERATORS[output, control], denominator
