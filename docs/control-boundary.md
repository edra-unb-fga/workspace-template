# Flight control boundary

This is how the platform flies today. The [agreed flight behaviour](flight-behaviour.md) replaces it once the new flight code is switched on (issue #92).

The mission chooses *where* to go and *when* to start or finish. The adapter translates local ENU waypoints to PX4's NED frame, handles arming and Offboard entry, streams `OffboardControlMode` and `TrajectorySetpoint`, and enforces action timeouts. PX4's position controller, attitude controller, actuator allocation, estimator, and configured failsafes remain responsible for stabilization. The starter does not publish body rates, thrust, actuator, or motor commands.

PX4 requires Offboard proof of life before switching modes and keeps checking it during flight. The adapter prestreams only `OffboardControlMode` for at least 1.2 seconds of PX4 time. It sends ARM once, waits for armed status and then requests Offboard if needed. It publishes `TrajectorySetpoint` only with fresh armed Offboard status, including during GoTo and the five-wall-second handoff after a successful hold. An observed loss of authority clears the handoff and revokes pending success immediately, even between control ticks. An onboard transition can still precede the corresponding status callback. The timer runs independently of BT actions. A stale telemetry sample, action timeout, or cancellation requests PX4 Land and stops the Offboard stream. PX4's configured Offboard-loss Land action provides the final guard when the process stalls entirely. Land success requires fresh landed and disarmed telemetry, using the same safety check as execution completion. Old confirmation keeps the action pending until fresh telemetry arrives or its deadline expires. The current adapter holds
`TrajectorySetpoint.yaw = 0` in PX4 NED (north in its estimated heading frame);
mission-specific yaw is not configurable yet. The front-camera inspection fixture
places its target toward world +Y to match this heading in the pinned simulation,
rather than assuming the initial vehicle spawn yaw persists after takeoff.

The adapter bounds position telemetry age to two wall-clock seconds and status age to eight.
Status is published much less often than position when Gazebo runs slowly; a two-second
status limit caused an unnecessary Land request on a constrained runner. Control, action
wake-up and state timers use a steady clock, so cancellation and safety deadlines continue
when Gazebo is paused. Message stamps, target holds and Offboard prestream use simulation
time in SITL. Outside simulation, message stamps still use the ROS clock, while
target holds use monotonic elapsed time so system clock corrections cannot shorten
or extend a hold. Prestream duration comes from PX4 status timestamps in both modes.
Switching clock sources during an execution, a backwards simulation clock or a change
to estimator reset counters triggers recovery. See [PX4's ROS 2 time guidance](https://docs.px4.io/main/en/ros2/user_guide).

The adapter checks status and land detection source stamps in microseconds against
the shared simulation clock, independently of wall-clock receipt age. It ignores
zero, duplicate or regressing stamps and allows up to 250 ms of clock lead and
2.5 seconds of lag. Landed and explicitly disarmed samples must be within 1.5
seconds of each other. The adapter serializes entry commands and matches
`VehicleCommandAck` by command, source time and destination (system 1, component
191). Idle Hold uses a separate sender. An observed armed or armed Offboard
transition can resolve a missing ACK. After dispatch, both safety samples must
postdate the command boundary and its processing evidence. An accepted arm needs
an observed armed transition. A definitive rejection permits confirmation without
that transition. An ambiguous outcome expires as unconfirmed and prevents rearm.

An execution ID reserves the adapter. GoTo coordinates are offsets from the execution's
fixed ENU origin, captured before the first takeoff; they are not offsets from the latest
landing point. Takeoff altitude is relative to the current ground position. A landed and
disarmed vehicle can take off again within the same execution. A different execution is
rejected until completion or recovery releases ownership. Reserved or invalidated
executions reject competing goals and premature releases; `/flight/state` exposes
`safe`, `last_released_execution_id`, and `execution_id`, while `/flight/finish_execution`
reports typed statuses (`STATUS_REJECTED`, `STATUS_RELEASED`, `STATUS_RECOVERING`,
`STATUS_UNCONFIRMED`). After confirmed landing and
disarming, the adapter requests PX4 Hold (AUTO/LOITER). This avoids leaving the idle
vehicle in Offboard without heartbeat, or in Position mode requiring RC input, either
of which prevents this no-RC simulator from becoming ready for another execution.

Cancellation and timeout request Land and wait up to the configured recovery timeout (default 60 wall seconds in the adapter; 65 seconds in the executor) for fresh landed/
disarmed telemetry. A scenario whose recovery timeout is too short to land is refused
before startup (see the [scenario contract](scenarios.md)). If confirmation is missing, the adapter reports a fault and rejects
new actions; inspect `/flight/state` and reset the simulation with `--restart`. Estimator
reset counters or a backwards simulation clock invalidate the coordinate context and
trigger the same recovery. The starter cannot guarantee a landing if PX4 or simulation
telemetry stops; it reports recovery as unconfirmed instead of claiming success.

The adapter rechecks execution clock and estimator counters at the hold decision,
action delivery and finish. When an invalidated execution is physically safe to
release, a request to finish successfully receives `accepted=false`, `safe=true`
and `STATUS_RELEASED`. The executor fails that mission.

The executor prefixes the ExecuteTree result message with the runtime execution
ID. Each `tools/demo mission` or `tools/demo verify` invocation creates a private file in `.runtime`
and passes its name to the client. An image built before this option existed refuses to start the mission, so rebuild it.
On SIGINT, SIGTERM, SIGQUIT or SIGHUP (a closed terminal) the launcher removes that file and keeps Compose attached.
The client checks for removal while waiting for readiness, immediately before
dispatch, and while awaiting acceptance or completion. Before dispatch it exits
without sending a goal. After dispatch it cancels the assigned goal UUID and
queries that UUID's terminal result. This also applies to a request timeout.
The cancellation RPC has a five-second budget. After cancellation the client
allows the scenario's recovery timeout (65 wall seconds by default) for the
terminal result and landing evidence. It requires fresh safe state naming the
same released execution. An explicit cancellation before the BeginExecution
node starts has no reservation to release. Missing identity or release evidence
produces an unresolved warning. The isolated failsafe test resumes its adapter
before targeted cancellation and bounded finish cleanup.

Explicit executor shutdown closes admission immediately. With a live ROS
context, a spinning executor and a reachable adapter it allows a short finish
RPC (up to 500 ms during shutdown). This cannot guarantee release during graph
teardown, signal-driven context shutdown or process death.

In simulation nobody can take over, so a missing radio or ground station does not block arming. Losing the Offboard heartbeat for 1 s and a critical battery both make PX4 land. Startup writes these [PX4 settings](px4-settings.md) and refuses to start if PX4 has others. None of them is about arming without a radio: PX4 asks for one only in modes that are flown with sticks, and Offboard is not one of them. These are simulation settings; a real vehicle needs a vehicle-specific review of link and failsafe parameters.

Relevant upstream references: [PX4 Offboard mode](https://docs.px4.io/main/en/flight_modes/offboard), [PX4 ROS 2 Offboard example](https://docs.px4.io/main/en/ros/ros2_offboard_control), and [PX4 failsafes](https://docs.px4.io/main/en/config/safety). The example is useful for message ordering, while this starter adds an action boundary, cancellation, stale-data checks, and bounded handoff. The first implementation is simulation-only until vehicle-specific flight review and hardware validation.

## The flight core, not in use yet

[`flight_core.py`](../src/px4_flight_adapter/px4_flight_adapter/flight_core.py) holds
the flight decisions of the coming adapter as one plain Python state machine, with its
messages and numbers in [`flight_types.py`](../src/px4_flight_adapter/px4_flight_adapter/flight_types.py).
It has no ROS, threads or clock of its own, and nothing uses it: today's flights still
follow the sections above. Issue #86 describes the flight behaviour that it implements,
and issue #91 connects it to ROS.

Its tests need neither ROS nor a simulator and take about a minute:

```bash
python3 -m pytest tests/platform/test_flight_core_*.py        # needs only pytest and PyYAML
python3 tests/platform/flight_random.py --flights 5000        # many more random flights
python3 tests/platform/flight_random.py --flights 1 --first 7 # one of them again, by its seed
```

A safety failure in a random flight is a fault in the core or in the simulated PX4.
Find out which one, then keep that seed as a fixed test.
