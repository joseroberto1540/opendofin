# OpenDoFin

OpenDoFin is a six-degree-of-freedom flight dynamics simulator for fixed-wing
civil aircraft, starting with the Cessna 172. It reads stability derivatives
from AVL or from a configuration file, trims the aircraft and simulates its
nonlinear response to control inputs.

The project is at an early stage. It is meant for study and early design work, not
for flight planning, pilot training or certification.

![Response to a rudder pulse](docs/images/rudder_pulse.png)

## Install

Python 3.11 or newer is required.

```
git clone https://github.com/joseroberto1540/opendofin.git
cd opendofin
python -m venv .venv
. .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -e ".[dev]"
```

## Use

```
opendofin trim aircraft/c172_roskam.toml --airspeed 220.1 --altitude 5000
opendofin simulate scenarios/rudder_pulse.toml --out out
opendofin avl data/avl/results/c172_wing_tail_fuselage_cruise.st
pytest
```

`simulate` writes a CSV file with the time history and a PNG figure.

## Layout

| Path | Content |
|---|---|
| `src/opendofin/` | Simulator package |
| `aircraft/` | Aircraft definitions (TOML) |
| `scenarios/` | Starting condition and control inputs (TOML) |
| `data/avl/` | AVL geometry, run cases and results for the Cessna 172 |
| `docs/data_sources.md` | Where each number comes from and what is unconfirmed |

To add an aircraft, copy a file in `aircraft/` and change its values. The
aerodynamic data can be typed in, as in `c172_roskam.toml`, or read from an AVL
`ST` output, as in `c172_avl.toml`. AVL controls must be named `elevator`,
`aileron` and `rudder`.

## Model

- Rigid body over a flat, non-rotating Earth, with a quaternion attitude and
  fixed-step RK4 integration. SI units inside; ft, slug and lb in the data files.
- Linear aerodynamic coefficients in stability axes about a reference point,
  including the alpha-dot terms, with a parabolic drag polar. Drag acts along
  the stability x axis, so its small side component in sideslip is left out.
- Constant-power propeller, `T = throttle * efficiency * P / V`.
- Standard atmosphere up to 11 km.

Not modelled yet: stall, wind, flaps, ground contact, propeller torque and
slipstream, engine power loss with altitude, fuel burn. The simulator warns when
alpha leaves the range set in the aircraft file.

## Checks

The tests cover the following at the cruise point (5000 ft, 220.1 ft/s):

- Small control inputs reproduce Roskam's published Cessna 172 transfer
  functions. The largest error allowed, relative to the peak, is 0.5 % for
  aileron and rudder over 20 s, 1.5 % for the elevator over 5 s and 5 % over 60 s.
- The AVL-based aircraft trims at the alpha and elevator that AVL found, within
  0.02 deg.
- The derivatives read from the AVL files match the coursework tables within 1 %.
- Torque-free motion conserves angular momentum and rotational energy.

Run them with `pytest`.

These checks show that the equations are solved correctly for the given
derivatives. They do not validate the model against flight test data.

## Data and credits

The Cessna 172 AVL geometry comes from a Flight Mechanics course assignment done
by the author and a classmate at the Federal University of Santa Catarina (UFSC),
Brazil. The reference derivatives are from J. Roskam, *Airplane Flight Dynamics*.
See [docs/data_sources.md](docs/data_sources.md) for details.

AVL is a separate program by Mark Drela and Harold Youngren and is not included.
You need it only to generate data for a new aircraft. This project is not
affiliated with the authors of AVL or with Cessna.

## License

[MIT](LICENSE).
