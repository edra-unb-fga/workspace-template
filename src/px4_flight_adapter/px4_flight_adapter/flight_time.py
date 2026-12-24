"""Flight time, and the one place that turns PX4's stamps into it. Also notices when PX4 has started again.

Flight time is in seconds. All limits of the flight core count in it. ROS time is what other programs stamp their
messages with. In simulation both are the simulator's clock. On a real drone ROS time is the computer's wall clock,
which can be set to another time at any moment, so flight time is the steady clock there. It is the raw one: Linux
lets the usual one run faster or slower while it corrects the wall clock, by up to 8 % with chrony. Then all of PX4's
data would seem to get older and older.

PX4 must send its own clock as it is, the time since it started: ``UXRCE_DDS_SYNCT=0``. Otherwise it mixes its guess
of our wall clock into every stamp, and nobody can take that out again for sure.
"""

import time

WALL_CLOCK = 1e9  # s. PX4's own clock gets there after 31 years, and a wall clock was there in 2001
WRONG_SETTING = 'PX4 stamps its messages with a wall clock: set UXRCE_DDS_SYNCT to 0 and restart PX4'


class SimulatorTime:
    """One clock for everything: PX4 runs on the simulator's clock.

    PX4 has started again

    - when the stamps of its status run backwards. One such status can be a late one, so it takes two in a row; or
    - when it has forgotten why it last armed. It remembers that for as long as it runs. A new PX4 in the same
      simulation goes on with the same clock, so there it is the only sign.

    Only the status counts, which comes at least twice a second. Other messages may arrive late, and say nothing.
    What this misses: a new PX4 that is first heard when its clock is already past the old one's, or in simulation,
    if the old one had never armed. Nothing can have flown then.
    """

    def __init__(self, ros_now):
        self.now = ros_now
        self.boots = 0
        self.unreadable = ''  # why nobody can read PX4's stamps
        self._newest = self._arm_reason = 0
        self._late = False  # the last status was older than the one before it

    def flight(self, stamp):
        """PX4's stamp (us) in flight time, or None as long as nobody can tell."""
        return None if self.unreadable else stamp / 1e6

    def to_ros(self, flight):
        return flight

    def from_ros(self, stamp):
        return stamp

    def see_status(self, msg):
        """Take each VehicleStatus before it goes to the core. Counts PX4's starts."""
        self.unreadable = WRONG_SETTING if msg.timestamp / 1e6 > WALL_CLOCK else ''
        before, self._late = self._late, msg.timestamp < self._newest
        if self._late and not before:
            return
        if self._late or (self._arm_reason != 0 and msg.latest_arming_reason == 0):
            self.boots += 1
            self._late = False
            self._forget()
        self._newest, self._arm_reason = msg.timestamp, msg.latest_arming_reason
        self._learn(msg.timestamp / 1e6)

    def _forget(self):
        """A new PX4 has a new clock."""

    def _learn(self, stamp):
        """PX4's clock showed this (s) just before now."""


class ComputerTime(SimulatorTime):
    """A real drone. Flight time is this computer's steady clock.

    "Now minus the stamp" of a message that has just arrived is the moment when PX4 started, plus the delay of that
    message. So the smallest one is the best one. It may grow slowly, because no two clocks run equally fast.

    This cannot see a delay that every message has had since PX4 or this node started. All data is older by that
    much than it seems. A delay that grows later is seen in full, as the age of the data, unless it grows by less than CREEP.
    """

    CREEP = 2e-4  # s per s. How much faster than PX4's clock ours may run

    def __init__(self, ros_now):
        super().__init__(lambda: time.clock_gettime(time.CLOCK_MONOTONIC_RAW))
        self._ros_now = ros_now
        self._started = self._learned_at = None

    def _forget(self):
        self._started = None

    def _learn(self, stamp):
        now = self.now()
        started = now - stamp
        if self._started is not None:
            started = min(started, self._started + self.CREEP * (now - self._learned_at))
        self._started, self._learned_at = started, now

    def flight(self, stamp):
        flight = super().flight(stamp)
        return None if flight is None or self._started is None else flight + self._started

    def to_ros(self, flight):
        return flight + self._ros_now() - self.now()

    def from_ros(self, stamp):
        return stamp - self._ros_now() + self.now()
