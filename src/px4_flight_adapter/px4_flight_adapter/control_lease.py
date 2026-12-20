"""Pure timing rules for Offboard ownership."""

LANDED_MAX_AGE_S = 8.0


def telemetry_fresh(now, status_at, position_at, status_max_age=8.0, position_max_age=2.0):
    return (status_at > 0 and position_at > 0
            and now - status_at < status_max_age
            and now - position_at < position_max_age)


def landed_fresh(now, landed_at, landed_max_age=LANDED_MAX_AGE_S):
    return landed_at > 0 and now - landed_at < landed_max_age


def action_live(now, start, timeout, status_at, position_at):
    return now - start <= timeout and telemetry_fresh(now, status_at, position_at)


def handoff_live(now, until, status_at, position_at):
    return now < until and telemetry_fresh(now, status_at, position_at)


def offboard_stream_ready(start_us, current_us, required_us=1_200_000):
    return start_us > 0 and current_us >= start_us + required_us


# In SITL the XRCE source clock and ROS /clock both follow Gazebo. Permit
# asynchronous clock delivery, but never refresh evidence by replaying a stamp.
SOURCE_MAX_AGE_US = 2_500_000
SOURCE_MAX_LEAD_US = 250_000
SOURCE_PAIR_SKEW_US = 1_500_000


def source_fresh(stamp_us, now_us):
    return (stamp_us > 0 and now_us > 0
            and -SOURCE_MAX_LEAD_US <= now_us - stamp_us <= SOURCE_MAX_AGE_US)


def coherent_disarm(status_us, landed_us, boundary_us):
    return (min(status_us, landed_us) > boundary_us
            and abs(status_us - landed_us) <= SOURCE_PAIR_SKEW_US)
