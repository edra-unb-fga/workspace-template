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

## Before a first hover with a real drone

Nobody has flown this on a real drone yet. The facts below come from PX4 v1.18's source, not from trials. Practise each way to take over with the propellers off, and look at `flight/state`: the mode switch and the sticks show `control: 2` (a pilot). The kill switch never does. With it, `armed: false` and `control: 0` come after about 5 s, and `mission_ending_code: 300` says that a pilot ended the mission. When the mission is released, `last_mission_code` keeps the 300.

**Settings.** Nothing here writes or checks PX4's settings on a real drone yet ([#147](https://github.com/edra-unb-fga/workspace-template/issues/147)). Set the ones of the [contract](flight-behaviour.md#5-px4-settings-this-depends-on) by hand and read them back. With PX4's defaults, these go wrong:

| Setting | Needed | With PX4's default |
|---|---|---|
| `COM_OBL_RC_ACT` | 4, Land | When our node stops, PX4 does not land. It changes to Position mode and follows the sticks. A throttle stick left at the bottom then means "descend" |
| `NAV_RCL_ACT` | 3, Land | When the radio is lost, PX4 flies home. More than 10 m away it first climbs to 60 m. Our height limit does not count there |
| `COM_RCL_EXCEPT` | 0 | This is the default. With the bit for Offboard set, PX4 ignores a lost radio during a mission |
| `COM_LOW_BAT_ACT` | 2, Land | At a critical battery PX4 only warns |
| `COM_FAIL_ACT_T` | 0 s | PX4 waits 5 s before it reacts |
| `UXRCE_DDS_SYNCT` | 0 | The flight node never becomes ready |

**Radio.** Check that it is connected before each mission. The drone also takes off without one, and PX4 then ignores the missing radio until one connects.

**Mode switch.** PX4 acts only when the switch *changes* its position. Our node selects Offboard by a command, so the switch may still stand on Position from flying by hand, and moving it "to Position" is then impossible. Before a mission, put it on a position that is **not** the mode for taking over, best Hold. The mode for taking over is **Position**, never Stabilized: there the throttle stick sets the thrust directly, and no position of it holds the height. Do not leave the switch on Stabilized, Manual or Acro either.

**Throttle stick.** Put it in the **middle** before each mission and leave it there. In Position and Altitude mode the middle holds the height. Left at the bottom, as after a landing, a takeover begins with a full descent, 1.5 m/s with PX4's default. Moving it quickly during a mission takes over too.

**Sticks.** They take over too, but only when moved fast: with `MAN_OVERRIDE_SPD` 1, about half the travel in 0.5 s. A slow push does nothing. -1 turns this off.

**Arm switch.** It also acts only on a change, and PX4 refuses to disarm with it in the air.

**Kill switch.** Leave it on **until the drone is reported disarmed**. It stops the motors at once, but PX4 stays armed and in Offboard for 5 s, and no message tells our node. Released within that time, the motors start again and the drone flies back to its goal.

**On the ground.** Choosing a mode does not stop a waiting mission: its next `Takeoff` selects Offboard again. Switch kill on before anybody walks up to the drone. PX4 does not arm with it. To end the mission, call the service `flight/land_now`: `ros2 service call /flight/land_now flight_interfaces/srv/LandNow "{reason: pilot}"`. `tools/demo land` does the same, but only in the simulation's container.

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
allows the scenario's recovery timeout (65 s by default) for the
terminal result and landing evidence. In slow motion it extends that wait in proportion. It requires a fresh state that names
that mission as the last one released. A mission that was cancelled before the BeginMission
node started has nothing to end. Missing identity or release evidence
produces an unresolved warning. A scenario whose recovery timeout is too short to land is refused
before startup (see the [scenario contract](scenarios.md)).

## PX4's settings in simulation

In simulation nobody can take over, so a missing radio or ground station does not block arming. Losing the Offboard heartbeat for 1 s and a critical battery both make PX4 land. Startup writes these [PX4 settings](px4-settings.md) and refuses to start if PX4 has others. None of them is about arming without a radio: PX4 asks for one only in modes that are flown with sticks, and Offboard is not one of them. The reaction to a lost radio is set to Land as well. It does nothing here, because PX4 ignores a radio that was missing when it armed. These are simulation settings; a real vehicle needs a vehicle-specific review of link and failsafe parameters.

`tools/demo failsafe` tests that guard: it takes off, freezes the flight node, and PX4 must land and disarm without it. Then it wakes the node, which must release the mission.

Relevant upstream references: [PX4 Offboard mode](https://docs.px4.io/main/en/flight_modes/offboard), [PX4 ROS 2 Offboard example](https://docs.px4.io/main/en/ros/ros2_offboard_control), and [PX4 failsafes](https://docs.px4.io/main/en/config/safety). The implementation is simulation-only until vehicle-specific flight review and hardware validation.

## Test the flight decisions

[`flight_core.py`](../src/px4_flight_adapter/px4_flight_adapter/flight_core.py) holds every flight decision as one plain Python state machine, with its messages and numbers in [`flight_types.py`](../src/px4_flight_adapter/px4_flight_adapter/flight_types.py). It has no ROS, threads or clock of its own. Its tests need neither ROS nor a simulator and take about a minute:

```bash
python3 -m pytest tests/platform/test_flight_core_*.py        # needs only pytest and PyYAML
python3 tests/platform/flight_random.py --flights 5000        # many more random flights
python3 tests/platform/flight_random.py --flights 1 --first 7 # one of them again, by its seed
python3 tests/platform/flight_random.py --restart --flights 50
```

With `--restart`, the mission program dies during a climb and starts again with a fresh mission ID.
The link repeats the old cancellation and progress message. Even if the new goal has the same
number, only its own mission may cancel it. Replay with the same option, seed and Python version.

A safety failure in a random flight is a fault in the core or in the simulated PX4.
Find out which one, then keep that seed as a fixed test.
