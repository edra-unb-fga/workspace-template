"""Flight time, and the one place that turns PX4's stamps into it. Also notices when PX4 has started again.

Flight time is in seconds. All limits of the flight core count in it. ROS time is what other programs stamp their
messages with. In simulation both are the simulator's clock. On a real drone ROS time is the computer's wall clock,
which can be set to another time at any moment, so flight time is the steady clock there.
"""

import time

RESTART = 2.0  # s. How far PX4's start must seem to move before it counts as a new one


class SimulatorTime:
    """One clock for everything. PX4 runs on the simulator's clock, and with UXRCE_DDS_SYNCT=0 it sends it unchanged.

    So PX4's clock does not show a restart: a new PX4 in the same simulation goes on with the same time. What does:

    - why PX4 last armed. It is remembered for as long as PX4 runs, so it only returns to "never" in a new one;
    - PX4's stamps running backwards. Then the whole simulator started again, and PX4 with it.

    What this misses: a new PX4 in the same simulation before the first arming. The drone has not moved by then.
    """

    def __init__(self, ros_now):
        self.now = ros_now
        self.boots = 0
        self._arm_reason = self._newest = 0

    def flight(self, stamp):
        """PX4's stamp (us) in flight time, or None as long as nobody can tell."""
        return stamp / 1e6

    def px4(self, now):
        """Flight time as PX4 wants it on a message (us)."""
        return round(now * 1e6)

    def to_ros(self, flight):
        return flight

    def from_ros(self, stamp):
        return stamp

    def see_status(self, msg):
        """Count PX4's starts, from each VehicleStatus before it goes to the core."""
        again = self._forgot_arming(msg) or msg.timestamp / 1e6 < self._newest - RESTART
        self._newest = msg.timestamp / 1e6
        self.boots += again

    def _forgot_arming(self, msg):
        old, self._arm_reason = self._arm_reason, msg.latest_arming_reason
        return old != 0 and self._arm_reason == 0

    def see_timesync(self, msg):
        """PX4 does not send it in simulation."""


class ComputerTime(SimulatorTime):
    """A real drone. Flight time is this computer's steady clock.

    PX4 stamps a message with this computer's wall clock, as well as it knows it: its own clock (time since it
    started) minus ``estimated_offset``. That estimate follows a step of the wall clock only after about 11 s, so
    the wall clock is taken out again. ``timesync_status`` has what is needed for that:

    - ``remote_timestamp + observed_offset`` is one reading of PX4's own clock. The wall clock cancels out, so a
      step of it changes nothing;
    - now minus that reading is the moment when PX4 started. A message that comes late makes it look a little
      later. A restart moves it by all the time that the old PX4 had been running, never less than some seconds.
    """

    CREEP = 2e-4  # how much faster than PX4's clock ours may run

    def __init__(self, ros_now):
        super().__init__(time.monotonic)
        self._ros_now = ros_now
        self._offset = self._started = self._reading = None

    def see_timesync(self, msg):
        reading = (msg.remote_timestamp + msg.observed_offset) / 1e6
        started = self.now() - reading
        if self._started is None:
            self._started = started
        elif started > self._started + RESTART:
            self.boots += 1
            self._started = started
        else:
            # The earliest is the best one: it came with the least delay.
            self._started = min(started, self._started + self.CREEP * (reading - self._reading))
        self._reading, self._offset = reading, msg.estimated_offset

    def see_status(self, msg):
        self.boots += self._forgot_arming(msg)

    def flight(self, stamp):
        return None if self._started is None else (stamp + self._offset) / 1e6 + self._started

    def px4(self, now):
        # 0 lets PX4 use the moment of arrival.
        return 0 if self._started is None else round((now - self._started) * 1e6) - self._offset

    def to_ros(self, flight):
        return flight + self._ros_now() - self.now()

    def from_ros(self, stamp):
        return stamp - self._ros_now() + self.now()
