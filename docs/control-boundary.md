# Flight control boundary

The mission chooses *where* to go and *when* to start or finish. The [flight node](flight-node.md) turns that into PX4's messages, and is the only program that commands PX4. PX4's position controller, attitude controller, actuator allocation, estimator and configured failsafes keep the drone stable. Nothing here publishes body rates, thrust, actuator or motor commands.

What the drone does in every situation is the [agreed flight behaviour](flight-behaviour.md). In short:

- A cancelled or failed goal brakes and hovers. It does not land.
- When the mission ends in the air, for whatever reason, the drone brakes and PX4 lands it.
- When a pilot or a PX4 failsafe takes over, the flight node goes silent and the mission ends.
- When the flight node itself is gone, PX4 misses the heartbeat and lands by itself.

## Who may end a flight

| Who | How | When it works |
|---|---|---|
| The mission program | `flight/end_mission` with its own ID | While it runs. If it hangs, the drone lands after 5 s without a sign of life |
| Anybody | `tools/demo land`, which calls `flight/land_now` | Also when the mission program hangs. It prints the answer. Refused while a pilot or PX4 flies. Without a mission it only says so |
| `tools/demo mission --cancel`, or Ctrl-C in `tools/demo mission` | Cancels the mission at the mission program | While the mission program runs |

## The mission client

The mission program puts the mission ID in front of the result of `/mission/execute`.
Each `tools/demo mission` or `tools/demo verify` invocation creates a private file in `.runtime`
and passes its name to the client. An image built before this option existed refuses to start the mission, so rebuild it.
On SIGINT, SIGTERM, SIGQUIT or SIGHUP (a closed terminal) the launcher removes that file and keeps Compose attached.
The client checks for removal while waiting for readiness, immediately before
dispatch, and while awaiting acceptance or completion. Before dispatch it exits
without sending a goal. After dispatch it cancels the assigned goal UUID and
queries that UUID's terminal result. This also applies to a request timeout.
The cancellation RPC has a five-second budget. After cancellation the client
allows the scenario's recovery timeout (65 wall seconds by default) for the
terminal result and landing evidence. It requires a fresh state that names
that mission as the last one released. A mission that was cancelled before the BeginMission
node started has nothing to end. Missing identity or release evidence
produces an unresolved warning. A scenario whose recovery timeout is too short to land is refused
before startup (see the [scenario contract](scenarios.md)).

## PX4's settings in simulation

In simulation nobody can take over, so a missing radio or ground station does not block arming. Losing the Offboard heartbeat for 1 s and a critical battery both make PX4 land. Startup writes these [PX4 settings](px4-settings.md) and refuses to start if PX4 has others. None of them is about arming without a radio: PX4 asks for one only in modes that are flown with sticks, and Offboard is not one of them. These are simulation settings; a real vehicle needs a vehicle-specific review of link and failsafe parameters.

`tools/demo failsafe` tests that guard: it takes off, freezes the flight node, and PX4 must land and disarm without it. Then it wakes the node, which must release the mission.

Relevant upstream references: [PX4 Offboard mode](https://docs.px4.io/main/en/flight_modes/offboard), [PX4 ROS 2 Offboard example](https://docs.px4.io/main/en/ros/ros2_offboard_control), and [PX4 failsafes](https://docs.px4.io/main/en/config/safety). The implementation is simulation-only until vehicle-specific flight review and hardware validation.

## Test the flight decisions

[`flight_core.py`](../src/px4_flight_adapter/px4_flight_adapter/flight_core.py) holds every flight decision as one plain Python state machine, with its messages and numbers in [`flight_types.py`](../src/px4_flight_adapter/px4_flight_adapter/flight_types.py). It has no ROS, threads or clock of its own. Its tests need neither ROS nor a simulator and take about a minute:

```bash
python3 -m pytest tests/platform/test_flight_core_*.py        # needs only pytest and PyYAML
python3 tests/platform/flight_random.py --flights 5000        # many more random flights
python3 tests/platform/flight_random.py --flights 1 --first 7 # one of them again, by its seed
```

A safety failure in a random flight is a fault in the core or in the simulated PX4.
Find out which one, then keep that seed as a fixed test.

### Whole-system random trouble

[`system_random.py`](../tests/platform/system_random.py) generates a mission shape and random trouble from a seed — delayed, duplicated, swapped or missing topics in both directions, killed, frozen or restarted programs, position jumps, pilot takeover, `land_now` and battery failsafe — and checks the contract rules from [`flight-behaviour.md`](flight-behaviour.md) only on what the stand-in PX4 received, what the drone did and what the mission reported.

It runs in two layers: a fast in-process layer (`FlightCore` and mission lifecycle in virtual time) for hundreds of seeds, and a real ROS layer (`flight_node` and `mission_runner` or `demo.launch.py` against `StandIn`) for a fixed set of seeds in CI.

```bash
python3 tests/platform/system_random.py --runs 500            # fast in-process layer
python3 tests/platform/system_random.py --ros --runs 10       # real ROS programs (inside core)
python3 tests/platform/system_random.py --seed 7 --ros --shrink
python3 tests/platform/system_random.py --rules               # print the contract rules table
```
