"""Public selection of a headless policy and its application profile."""

from dataclasses import dataclass
from typing import Literal, final

from robocell_core.limits import Limits

from robocell_algorithms.following.continuation import ForecastFactory
from robocell_algorithms.following.forecast import Forecast
from robocell_algorithms.following.revolution import DEFAULT

Settings = tuple[bool, Limits, ForecastFactory]


@final
@dataclass(frozen=True)
class Strategy:
    """Bind one recovery mode to its motion profile and projection model."""

    _name: Literal["Search", "Predictive"]
    _limits: Limits = DEFAULT
    _forecast: ForecastFactory = Forecast

    def __call__(self) -> Settings:
        """Resolve the public choice into the common tracking lifecycle."""
        if self._name not in {"Search", "Predictive"}:
            message = "Expected Search or Predictive as the recovery strategy"
            raise ValueError(message)
        return self._name == "Predictive", self._limits, self._forecast
