"""Execution ownership and coordinate lifetime, independent of ROS transport."""
from dataclasses import dataclass
import math
import re


@dataclass
class ExecutionContext:
    execution_id: str
    origin_ned: tuple
    reset_counters: tuple
    clock_ns: int
    use_sim_time: bool

    @classmethod
    def begin(cls, execution_id, position, counters, clock_ns, *, use_sim_time=True):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,96}', execution_id):
            raise ValueError('execution_id must be a bounded identifier')
        if len(position) != 3 or not all(math.isfinite(x) for x in position):
            raise ValueError('origin must be a finite 3D position')
        if clock_ns <= 0:
            raise ValueError('execution clock unavailable')
        return cls(execution_id, tuple(position), tuple(counters), clock_ns, use_sim_time)

    def target_ned(self, enu):
        # ENU axes remain parallel to world axes, independent of vehicle heading.
        return (self.origin_ned[0] + enu[1], self.origin_ned[1] + enu[0],
                self.origin_ned[2] - enu[2])

    def update_clock(self, clock_ns, counters, *, use_sim_time=True):
        # Never compare elapsed times across different clock epochs.
        if use_sim_time != self.use_sim_time:
            return False
        if clock_ns < self.clock_ns or tuple(counters) != self.reset_counters:
            return False
        self.clock_ns = clock_ns
        return True
