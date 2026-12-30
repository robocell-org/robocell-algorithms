"""Preserve candidate cells and allowed floor across Predictive adapters."""

from math import floor

import pytest
from hamcrest import assert_that, equal_to
from robocell_core.searching import Point
from robocell_core.space import Cell

from robocell_algorithms.following.route import Route
from robocell_algorithms.interfaces.resolving import Cells


def cell(point: Point) -> Cell:
    """Locate a point on the translated 5 cm grid."""
    return floor((point[0] + 1.125) / 0.05), floor((point[1] + 2.075) / 0.05)


@pytest.mark.parametrize(
    ("lower", "reason", "candidates", "size"),
    [
        (100, "passage", ((55, 74),), 524),
        (-1, "frontier", ((55, 38),), 915),
        (0, "ambiguous", (), 0),
    ],
)
def test_a_turn_depends_on_the_known_lower_arm(
    lower: int, reason: str, candidates: Cells, size: int
) -> None:
    cells = [100] * (65 * 83)
    for y in range(1, 82):
        cells[65 * y + 48 : 65 * y + 63] = [lower if y < 34 else 0] * 15
    for y in range(34, 49):
        cells[65 * y + 1 : 65 * y + 63] = [0] * 62
    route = Route(cells, 65, 0.05, cell)
    mode, points, area = route.resolve(((29, 41), (39, 41)), (22, 41))
    assert_that(
        (mode, points, len(area), area.issuperset(points)),
        equal_to((reason, candidates, size, True)),
        "Route selection did not preserve the mapped alternatives",
    )


@pytest.mark.parametrize(
    ("robot", "reason", "candidates", "size"),
    [
        ((54, 35), "unknown", (), 0),
        ((42, 47), "observation", ((61, 47),), 1740),
    ],
)
def test_a_pillar_allows_only_a_view_before_the_entrance(
    robot: Cell, reason: str, candidates: Cells, size: int
) -> None:
    cells = [100] * (79 * 79)
    for y in range(1, 74):
        cells[79 * y + 49 : 79 * y + 68] = [-1 if y <= 10 else 0] * 19
    for y in range(40, 54):
        cells[79 * y + 10 : 79 * y + 49] = [0] * 39
    for y in range(37, 40):
        cells[79 * y + 60] = 100
    trail = ((60, 42), (60, 41), (60, 40), (60, 39), (61, 38), (61, 37))
    mode, points, area = Route(cells, 79, 0.05, cell).resolve(trail, robot)
    assert_that(
        (mode, points, len(area), (60, 37) in area),
        equal_to((reason, candidates, size, False)),
        "The obstruction did not exclude an unsafe approach",
    )
