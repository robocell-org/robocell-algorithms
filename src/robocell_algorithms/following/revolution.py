"""One physical turn within the original loss window."""

from dataclasses import dataclass
from math import isclose, remainder, sqrt, tau
from typing import Protocol, Self, final, override

from robocell_core.limits import Limits
from robocell_core.predicting import Episode

from robocell_algorithms.detection.recent import OBSERVATION

SPEED = 1.0
ACCELERATION = 1.0
DEFAULT = Limits(0.22, SPEED, ACCELERATION)


class _Turning(Protocol):
    """Measure physical progress and bound observation time."""

    def advance(self, stamp: int, yaw: float) -> Self: ...
    def possible(
        self, now: int, deadline: int, limits: Limits = DEFAULT
    ) -> bool: ...
    def complete(self) -> bool: ...
    def expired(self, now: int, deadline: int) -> bool: ...
    def visible(self, stamp: int, now: int, owner: Episode) -> bool: ...


@final
@dataclass(frozen=True)
class Revolution(_Turning):
    """Accumulate signed yaw changes through wrap and retain the final angle."""

    _stamp: int
    _yaw: float
    _angle: float = 0.0
    _end: int = -1

    @override
    def advance(self, stamp: int, yaw: float) -> Self:
        """Ignore duplicate headings and count backtracking against progress."""
        if stamp <= self._stamp or self.complete():
            return self
        angle = self._angle + remainder(yaw - self._yaw, tau)
        end = stamp if angle >= tau or isclose(angle, tau) else -1
        return Revolution(stamp, yaw, angle, end)

    @override
    def complete(self) -> bool:
        """Require physical evidence for the entire sweep."""
        return self._end >= 0

    @override
    def possible(
        self, now: int, deadline: int, limits: Limits = DEFAULT
    ) -> bool:
        """Budget cruise plus the two half-ramp losses at configured limits."""
        profile = limits()
        acceleration = profile["acceleration"]
        peak = min(profile["angular"], sqrt(tau * acceleration))
        duration = (tau / peak + peak / acceleration) * 1_000_000_000
        return deadline - now >= duration and not self.expired(now, deadline)

    @override
    def expired(self, now: int, deadline: int) -> bool:
        """Allow one camera lifetime at rest within the original deadline."""
        return now >= deadline or now - self._stamp not in OBSERVATION

    @override
    def visible(self, stamp: int, now: int, owner: Episode) -> bool:
        """Keep only captures made during this loss and by the last angle."""
        return (
            owner[1] < stamp < owner[2]
            and not self.expired(now, owner[2])
            and now - stamp in OBSERVATION
            and (not self.complete() or stamp <= self._end)
        )
