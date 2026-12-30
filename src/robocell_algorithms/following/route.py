"""A Predictive route decision on one verified occupancy snapshot."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Protocol, final, override

from robocell_core.searching import Point
from robocell_core.space import Cell

from robocell_algorithms.following.clearance import Clearance
from robocell_algorithms.following.floor import Floor
from robocell_algorithms.following.junction import Junction
from robocell_algorithms.following.lookout import Lookout
from robocell_algorithms.interfaces.resolving import Cells, Choice


class _Routing(Protocol):
    """Distinguish a traversable arm from a safe observation position."""

    def resolve(self, trail: Cells, robot: Cell) -> Choice: ...


@final
@dataclass(frozen=True)
class Route(_Routing):
    """Restrict the approach to a visible viewpoint at an unsafe entrance."""

    _cells: Sequence[int]
    _width: int
    _spacing: float
    _cell: Callable[[Point], Cell]

    @override
    def resolve(self, trail: Cells, robot: Cell) -> Choice:
        """Return the reason, candidate cells and permitted region."""
        decision = Junction(
            self._cells, self._width, self._spacing, robot
        ).resolve(trail)
        floor = Floor(self._cells, self._width)
        clearance = Clearance(floor, self._cell, self._spacing, decision[2])
        if decision[0] in {"passage", "frontier"} and not clearance.safe(
            trail[-1]
        ):
            lookout = Lookout(floor, self._spacing, robot)
            return lookout.observe(trail, lookout.reached(), approach=True)
        return decision
