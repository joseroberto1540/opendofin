"""Conversion factors to SI. Everything inside the simulator is SI and radians."""

import math

FT = 0.3048
LBF = 4.4482216152605
SLUG = LBF / FT
SLUG_FT2 = SLUG * FT**2
HP = 550.0 * FT * LBF
DEG = math.pi / 180.0
G0 = 9.80665
