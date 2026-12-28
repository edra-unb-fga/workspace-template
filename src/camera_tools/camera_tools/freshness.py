"""Age of a measurement and silence of a sender are different questions."""

from dataclasses import dataclass


@dataclass(frozen=True)
class AgeLimit:
    """Seconds on the source clock. Allow only the skew the two clocks can actually have."""

    seconds: float
    lead: float = 0.0

    def accepts(self, age):
        return -self.lead <= age <= self.seconds


@dataclass(frozen=True)
class Silence:
    """Time since receipt on the computer clock, even while simulation is paused."""

    limit: float
    inclusive: bool = True

    def heard(self, now, received):
        gap = now - received
        return gap >= 0 and (gap <= self.limit if self.inclusive else gap < self.limit)
