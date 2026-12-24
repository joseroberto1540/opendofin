"""Scenario files: a trimmed starting point plus control inputs."""

import tomllib
from dataclasses import dataclass, replace
from pathlib import Path

from .aircraft import Aircraft, load_aircraft
from .dynamics import Controls
from .simulation import SimulationResult, simulate
from .trim import TrimPoint, trim
from .units import DEG, FT

_CHANNELS = ("elevator", "aileron", "rudder", "throttle")


@dataclass(frozen=True)
class ControlInput:
    """An offset from trim, active from `start` until `end` (rad or fraction)."""

    channel: str
    amplitude: float
    start: float
    end: float


@dataclass(frozen=True)
class Scenario:
    name: str
    aircraft: Aircraft
    airspeed: float
    altitude: float
    climb_angle: float
    duration: float
    step: float
    inputs: tuple[ControlInput, ...]

    def run(self) -> tuple[TrimPoint, SimulationResult]:
        point = trim(self.aircraft, self.airspeed, self.altitude, self.climb_angle)
        result = simulate(self.aircraft, point.state,
                          lambda t: self._controls(point.controls, t),
                          self.duration, self.step)
        return point, result

    def _controls(self, base: Controls, time: float) -> Controls:
        values = {name: getattr(base, name) for name in _CHANNELS}
        for item in self.inputs:
            # The tolerance absorbs rounding in the accumulated time.
            if item.start - 1e-9 <= time < item.end - 1e-9:
                values[item.channel] += item.amplitude
        return replace(base, **values)


def load_scenario(path: str | Path) -> Scenario:
    """Load a scenario TOML file. The aircraft path is relative to that file."""
    path = Path(path)
    with path.open("rb") as stream:
        data = tomllib.load(stream)
    try:
        return Scenario(
            name=data["name"],
            aircraft=load_aircraft(path.parent / data["aircraft"]),
            airspeed=data["trim"]["airspeed_fps"] * FT,
            altitude=data["trim"]["altitude_ft"] * FT,
            climb_angle=data["trim"].get("climb_angle_deg", 0.0) * DEG,
            duration=data["duration_s"],
            step=data.get("step_s", 0.01),
            inputs=tuple(_input(item) for item in data.get("inputs", [])),
        )
    except KeyError as error:
        raise ValueError(f"{path}: missing key {error}") from None


def _input(item: dict) -> ControlInput:
    channel = item["channel"]
    if channel not in _CHANNELS:
        raise ValueError(f"unknown control channel {channel!r}")
    amplitude = item["fraction"] if channel == "throttle" else item["deg"] * DEG
    start = item.get("start_s", 0.0)
    end = item.get("end_s", float("inf"))
    if end <= start:
        raise ValueError(f"{channel} input ends before it starts")
    return ControlInput(channel, amplitude, start, end)
