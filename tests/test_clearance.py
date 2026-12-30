"""Known space along the selected target passage."""

from math import floor

from hamcrest import assert_that, equal_to

from robocell_algorithms.following.clearance import Clearance
from robocell_algorithms.following.floor import Floor


def test_a_path_cannot_graze_a_wall_between_two_free_vertices() -> None:
    """Leave a known margin on both sides of the target."""
    cells = (0,) * 10 + (100,) + (0,) * 24

    clearance = Clearance(
        Floor(cells, 7),
        lambda point: (floor(point[0] + 0.5), floor(point[1] + 0.5)),
        1.0,
        frozenset((i, 2) for i in range(7)),
    )
    assert_that(
        clearance.contains(((1.0, 2.0), (5.0, 2.0))),
        equal_to(obj=False),
        "The route did not leave clearance next to the wall",
    )


def test_a_tiny_resolution_cannot_exhaust_the_cell_budget() -> None:
    """Reject an infeasible margin before enumerating its neighborhood."""
    cells = (0,) * 25
    clearance = Clearance(
        Floor(cells, 5),
        lambda point: (floor(point[0] + 0.5), floor(point[1] + 0.5)),
        1e-36,
        frozenset({(2, 2)}),
    )
    assert_that(
        clearance.permits((2.0, 2.0)),
        equal_to(obj=False),
        "The map did not reject an unrepresentable margin",
    )
