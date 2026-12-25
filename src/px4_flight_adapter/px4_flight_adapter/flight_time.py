"""Flight time: PX4's own clock. Also notices when PX4 has started again.

Flight time is in seconds, and all limits of the flight core count in it. PX4's stamps are never corrected: flight time
is the stamp plus one constant, which only changes when PX4 starts again. So two messages keep their order and
their distance. What has to be found out is only what PX4's clock shows now. In simulation that is the simulator's
clock, because PX4 runs on it. On a real drone it is estimated.

ROS time is what other programs stamp their messages with. On a real drone that is the computer's wall clock, which
can be set to another time at any moment. Nothing here depends on it.

PX4 must send its own clock as it is, the time since it started: ``UXRCE_DDS_SYNCT=0``. Otherwise it mixes its guess
of our wall clock into every stamp, and nobody can take that out again for sure.
"""

import time

WALL_CLOCK = 1e9  # s. PX4's own clock gets there after 31 years, and a wall clock was there in 2001
AHEAD = 1.0  # s. Whatever is further ahead of now is from an old PX4. Only a status is believed all the same
WRONG_SETTING = 'PX4 stamps its messages with a wall clock: set UXRCE_DDS_SYNCT to 0 and restart PX4'


class SimulatorTime:
    """In simulation. A new PX4 goes on with the simulator's clock, so the constant stays 0.

    PX4 has started again

    - when it has forgotten why it last armed. It remembers that for as long as it runs; or
    - when the stamps of its status run backwards. One such status is enough, because a late one cannot look like
      it: PX4 numbers what it sends, and the agent on our side drops what comes after a newer one.

    Only the status counts, which comes at least twice a second. What this misses: a new PX4 that is first heard
    when its clock is already past the old one's, if the old one had never armed. Nothing can have flown then.
    """

    def __init__(self, ros_now):
        self.ros_now = ros_now
        self.boots = 0
        self.unreadable = ''  # why nobody can read PX4's stamps
        self._constant = 0.0  # flight time minus PX4's clock. None: nothing heard yet
        self._newest = self._arm_reason = 0
        self._started = 0  # the stamp of the status that showed the last start of PX4

    def now(self):
        return self.ros_now()

    def flight(self, stamp):
        """PX4's stamp (us) in flight time, or None as long as nobody can tell."""
        return None if self.unreadable or self._constant is None else stamp / 1e6 + self._constant

    def heard(self, stamp):
        """The flight time of a message that has just come, by its stamp (us). None: nobody can tell, or it is from
        before PX4 started again.

        PX4's topics have no order among each other here, so such a message can come after the status that showed the
        start. Where the clock goes on, its stamp is older than that status. Where it begins again, it lies far ahead.
        """
        flight = self.flight(stamp)
        if flight is None or stamp < self._started or flight > self.now() + AHEAD:
            return None
        self._learn(stamp / 1e6)
        return flight

    def to_ros(self, flight):
        return flight + (self.ros_now() - self.now())

    def from_ros(self, stamp):
        return stamp - (self.ros_now() - self.now())

    def see_status(self, msg):
        """Take each VehicleStatus before it goes to the core. Counts PX4's starts."""
        again = msg.timestamp < self._newest or (self._arm_reason != 0 and msg.latest_arming_reason == 0)
        self.boots += again
        self._newest, self._arm_reason = msg.timestamp, msg.latest_arming_reason
        self.unreadable = WRONG_SETTING if msg.timestamp / 1e6 > WALL_CLOCK else ''
        if again:
            self._started = msg.timestamp
        if not self.unreadable:
            self._learn(msg.timestamp / 1e6, again)

    def _learn(self, stamp, again=False):
        """PX4's clock showed this (s) just before now. again: it is the first one since PX4 started again."""


class ComputerTime(SimulatorTime):
    """On a real drone. "Now" comes from this computer's steady clock and the message, of any kind, that had the
    smallest delay.

    A stamp that lies ahead of "now" shows that "now" was too early: it moves forward, never back. In between it runs
    a little slower than this computer's clock, by ALLOWANCE, because that clock may be faster than PX4's. If it
    is faster by more than that, data seems to get older, and in the end the core falls silent: the safe side.

    The steady clock is the raw one. Linux lets the usual one run up to 8 % faster or slower while a program such as
    chrony corrects the wall clock. Before the first status "now" only counts the seconds.

    This cannot see a delay that every message has had since PX4 or this node started. All data is older by that
    much than it seems. A delay that grows later is seen in full, as the age of the data, except for ALLOWANCE.
    """

    ALLOWANCE = 1e-4  # s per s. A common crystal is within 50 millionths of its frequency, and here are two of them

    def __init__(self, ros_now):
        super().__init__(ros_now)
        self._constant = None
        self._flight = self._read = self._steady()  # flight time at a moment of the steady clock

    def _steady(self):
        return time.clock_gettime(time.CLOCK_MONOTONIC_RAW)

    def now(self):
        return self._flight + (self._steady() - self._read) * (1 - self.ALLOWANCE)

    def _learn(self, stamp, again=False):
        now = self.now()
        if again or self._constant is None:
            self._constant = now - stamp  # flight time goes on, whatever PX4's new clock says
        if stamp + self._constant >= now:
            self._flight, self._read = stamp + self._constant, self._steady()
