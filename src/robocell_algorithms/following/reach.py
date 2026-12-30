"""Reachability shared by the current and projected forecast."""

from dataclasses import dataclass
from math import atan2, ceil
from typing import Protocol, final, override

from robocell_core.forecasting import Goal
from robocell_core.recovering import Scene
from robocell_core.searching import Point

from robocell_algorithms.following.continuation import Continuation
from robocell_algorithms.following.floor import Floor
from robocell_algorithms.following.lookout import Lookout
from robocell_algorithms.following.waypoint import Waypoint


class _Reachable(Protocol):
    """Reuse the known floor beneath the robot and check camera rays."""

    def observe(
        self, model: Continuation, point: Point, first: Point
    ) -> Goal: ...
    def __call__(self, point: Point) -> bool: ...


@final
@dataclass(frozen=True)
class Reach(_Reachable):
    """Require the same physical margin as the observation viewpoint."""

    _scene: Scene
    _robot: Point

    @override
    def observe(self, model: Continuation, point: Point, first: Point) -> Goal:
        (cells, width, spacing, _), (forward, _, cell, last), (_, _, area) = (
            self._scene
        )
        floor = Floor(cells, width)
        position = cell(point)
        if floor.clear(position, cell(last)):
            return model.inspect(point, last)
        trail = cell(forward(first)), cell(last)
        focus = Lookout(floor, spacing, cell(self._robot)).focus(
            position, trail, area
        )
        return (
            (point, atan2(focus[0][1] - position[1], focus[0][0] - position[0]))
            if focus
            else ()
        )

    @override
    def __call__(self, point: Point) -> bool:
        (cells, width, spacing, _), (_, _, cell, _), (mode, _, area) = (
            self._scene
        )
        floor = Floor(cells, width)
        if mode != "observation":
            area = Lookout(floor, spacing, cell(self._robot)).reached()
        return Waypoint(area, spacing).fits(cell(point), ceil(0.19 / spacing))
