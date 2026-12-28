"""Latest-frame handoff and diagnostic helpers shared by camera observers."""

import threading
import time
from dataclasses import dataclass
from typing import Any

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from camera_tools.freshness import AgeLimit, Silence


def stamp_ns(header) -> int:
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class LatestSlot:
    """Keep at most one pending item. Closing discards it and ends all waits."""

    def __init__(self):
        self._condition = threading.Condition()
        self._pending = None
        self._closed = False
        self._received = 0
        self._dropped = 0

    def put(self, item, received_wall_s=None):
        if received_wall_s is None:
            received_wall_s = time.monotonic()
        with self._condition:
            if self._closed:
                return
            self._received += 1
            if self._pending is not None:
                self._dropped += 1
            self._pending = (item, received_wall_s)
            self._condition.notify()

    def take(self, timeout_s=0.5) -> tuple[Any, float] | None:
        with self._condition:
            self._condition.wait_for(lambda: self._closed or self._pending is not None, timeout=timeout_s)
            result, self._pending = self._pending, None
            return result

    def close(self):
        with self._condition:
            self._closed = True
            self._pending = None
            self._condition.notify_all()

    @property
    def is_closed(self):
        with self._condition:
            return self._closed

    @property
    def received_count(self):
        with self._condition:
            return self._received

    @property
    def dropped_count(self):
        with self._condition:
            return self._dropped


@dataclass(frozen=True)
class FreshnessResult:
    is_fresh: bool
    sim_age_s: float
    wall_age_s: float
    reason: str


def evaluate_freshness(
    stamp_ns, now_sim_ns, received_wall_s, now_wall_s, *, max_age_s, max_wall_age_s=None
) -> FreshnessResult:
    """A camera shares our clock (no lead). Bound processing time even if simulation is paused."""
    if max_wall_age_s is None:
        max_wall_age_s = max_age_s
    sim_age = (now_sim_ns - stamp_ns) / 1e9 if stamp_ns else float('inf')
    wall_age = now_wall_s - received_wall_s
    if not stamp_ns:
        reason = 'missing_stamp'
    elif sim_age < 0 or wall_age < 0:
        reason = 'clock_rewind'
    elif not AgeLimit(max_age_s).accepts(sim_age):
        reason = 'sim_stale'
    elif not Silence(max_wall_age_s).heard(now_wall_s, received_wall_s):
        reason = 'wall_stale'
    else:
        reason = 'ok'
    return FreshnessResult(reason == 'ok', sim_age, wall_age, reason)


@dataclass(frozen=True)
class DiagnosticSnapshot:
    state: str
    last_accepted_stamp_ns: int
    last_accepted_wall_s: float
    last_received_wall_s: float
    count: int
    stale_results: int
    dropped_frames: int
    extra: tuple[tuple[str, str], ...] = ()


def build_diagnostic_array(
    name,
    hardware_id,
    snapshot,
    *,
    now_sim_ns,
    now_wall_s,
    max_age_s,
    max_wall_age_s=None,
    silence_timeout_s=5.0,
    ok_states=('observed',),
    now_msg,
) -> tuple[DiagnosticArray, str]:
    freshness = evaluate_freshness(
        snapshot.last_accepted_stamp_ns,
        now_sim_ns,
        snapshot.last_accepted_wall_s,
        now_wall_s,
        max_age_s=max_age_s,
        max_wall_age_s=max_wall_age_s,
    )
    state = snapshot.state
    if (
        not Silence(silence_timeout_s).heard(now_wall_s, snapshot.last_received_wall_s)
        or freshness.sim_age_s < 0
        or (
            not freshness.is_fresh
            and state != 'stale_result'
            # Before the first accepted frame, keep the specific rejection visible.
            and (freshness.reason != 'missing_stamp' or state in ok_states)
        )
    ):
        state = 'stale'

    values = (
        ('frame_age_s', str(freshness.sim_age_s)),
        ('wall_age_s', str(freshness.wall_age_s)),
        ('observations', str(snapshot.count)),
        ('stale_results', str(snapshot.stale_results)),
        ('dropped_frames', str(snapshot.dropped_frames)),
        *snapshot.extra,
    )
    status = DiagnosticStatus(
        name=name,
        hardware_id=hardware_id,
        message=state,
        level=DiagnosticStatus.OK if state in ok_states else DiagnosticStatus.WARN,
        values=[KeyValue(key=key, value=value) for key, value in values],
    )
    array = DiagnosticArray(status=[status])
    array.header.stamp = now_msg
    return array, state
