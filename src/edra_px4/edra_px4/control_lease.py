"""Pure timing rules for Offboard ownership."""


def telemetry_fresh(now, status_at, position_at, max_age=2.0):
    return status_at > 0 and position_at > 0 and now - status_at < max_age and now - position_at < max_age


def action_live(now, start, timeout, status_at, position_at):
    return now - start <= timeout and telemetry_fresh(now, status_at, position_at)


def handoff_live(now, until, status_at, position_at):
    return now < until and telemetry_fresh(now, status_at, position_at)
