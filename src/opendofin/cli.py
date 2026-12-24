"""Command line: trim an aircraft, run a scenario, inspect an AVL file."""

import argparse
import sys
from pathlib import Path

import numpy as np

from .aircraft import load_aircraft
from .avl import read_stability_file
from .scenario import load_scenario
from .trim import TrimPoint, trim
from .units import DEG, FT


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="opendofin", description=__doc__)
    commands = parser.add_subparsers(required=True)

    command = commands.add_parser("trim", help="find a steady flight condition")
    command.add_argument("aircraft", type=Path)
    command.add_argument("--airspeed", type=float, required=True, help="true airspeed, ft/s")
    command.add_argument("--altitude", type=float, required=True, help="ft")
    command.add_argument("--climb-angle", type=float, default=0.0, help="deg")
    command.set_defaults(run=_trim)

    command = commands.add_parser("simulate", help="run a scenario file")
    command.add_argument("scenario", type=Path)
    command.add_argument("--out", type=Path, default=Path("out"), help="output folder")
    command.set_defaults(run=_simulate)

    command = commands.add_parser("avl", help="show the derivatives in an AVL ST file")
    command.add_argument("file", type=Path)
    command.set_defaults(run=_avl)

    args = parser.parse_args(argv)
    try:
        args.run(args)
    except (ValueError, OSError, FloatingPointError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    return 0


def _trim(args) -> None:
    aircraft = load_aircraft(args.aircraft)
    print(aircraft.name)
    _print_trim(trim(aircraft, args.airspeed * FT, args.altitude * FT,
                     args.climb_angle * DEG))


def _simulate(args) -> None:
    from .plots import plot_history  # matplotlib is slow to import

    scenario = load_scenario(args.scenario)
    point, result = scenario.run()
    args.out.mkdir(parents=True, exist_ok=True)
    base = args.out / args.scenario.stem
    result.write_csv(base.with_suffix(".csv"))
    plot_history(result, f"{scenario.aircraft.name}: {scenario.name}",
                 base.with_suffix(".png"))
    _print_trim(point)
    for warning in result.warnings:
        print(f"warning: {warning}", file=sys.stderr)
    print(f"wrote {base.with_suffix('.csv')} and {base.with_suffix('.png')}")


def _avl(args) -> None:
    result = read_stability_file(args.file)
    print(f"alpha = {result.totals['Alpha']:.3f} deg, CL = {result.totals['CLtot']:.4f}")
    if result.static_margin is not None:
        print(f"static margin = {100 * result.static_margin:.1f} % of Cref")
    for name, value in result.derivatives.items():
        print(f"{name:14s} {value:10.4f} /rad")


def _print_trim(point: TrimPoint) -> None:
    print(f"alpha    = {np.degrees(point.alpha):8.3f} deg")
    print(f"theta    = {np.degrees(point.theta):8.3f} deg")
    print(f"elevator = {np.degrees(point.controls.elevator):8.3f} deg")
    print(f"throttle = {point.controls.throttle:8.3f}")


if __name__ == "__main__":
    sys.exit(main())
