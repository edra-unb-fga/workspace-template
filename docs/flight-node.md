# The new flight node

> **Not in use yet.** `flight_node` runs the [agreed flight behaviour](flight-behaviour.md). No launch file starts it. Until the switch-over (issue #92), today's adapter flies the drone, as the [flight control boundary](control-boundary.md) says. Never run both at once: PX4 cannot tell them apart.

`flight_node` is thin. It turns PX4's messages into the words of `flight_core.py`, gives them to it one at a time in the order they arrived, and sends what it answers. It decides nothing about flying. Its messages are in the package `flight_interfaces_next`, which gets the name `flight_interfaces` at the switch-over.

| File in `px4_flight_adapter` | What it does |
|---|---|
| `flight_core.py`, `flight_types.py` | Every flight decision. No ROS |
| `flight_node.py` | Topics, services, actions, the 20 ticks a second |
| `flight_messages.py`, `frames.py` | Translation of messages and frames |
| `flight_time.py` | The clocks, and whether PX4 has started again |
| `image_pose.py` | For other programs: where the drone was when an image was taken |

## What it publishes

The actions, services and topics are in [section 8 of the contract](flight-behaviour.md#8-messages). In detail:

- **`flight/state`**: on every change, and at least five times a second, also when the simulator stands still. The header is the time of publication.
- **`flight/odometry`**: PX4's pose, stamped with the moment PX4 measured it. Up to 100 a second.
- **TF**: `map` → `base_link`, `body_level`, `mission` and `takeoff`, in one message with each pose. `mission` and `takeoff` exist only during a mission.
- **To PX4**: the heartbeat, and either `goto_setpoint` or, for three messages after a position jump, `trajectory_setpoint`. PX4's heartbeat message has no value of its own for a goto: both kinds are position control, so both are announced as `position`.

What is not known is NaN or "not valid", never zero. A pose that PX4 marks as invalid is published with NaN and without TF. PX4 sends poses twice as often as the position message that reports a jump, so a pose waits for that message, up to 20 ms. If the map jumped between the two position messages around it, nobody can tell to which side it belongs, and it is dropped.

## What it needs from PX4

`/fmu/out/`: `vehicle_status`, `vehicle_land_detected`, `vehicle_local_position`, `vehicle_odometry`, `vehicle_command_ack`, `estimator_status_flags`, `failsafe_flags`, `battery_status` and, on a real drone, `timesync_status`. Without `timesync_status` a real drone never becomes ready.

`/fmu/in/`: `offboard_control_mode`, `goto_setpoint`, `trajectory_setpoint`, `vehicle_command`.

All of them are in PX4 v1.18's own topic list.

## Time

| | In simulation (`use_sim_time`) | On a real drone |
|---|---|---|
| Flight time, for all limits | The simulator's clock | The computer's steady clock |
| Stamps of our messages | The simulator's clock | The computer's wall clock |
| PX4's stamps | The simulator's clock, because PX4 runs on it and `UXRCE_DDS_SYNCT=0` sends them unchanged. Recorded: within 8 ms of `/clock` | PX4 converts them to the wall clock with its own estimate. `flight_time.py` takes that out again, with `timesync_status` |

So a step of the wall clock changes nothing in flight. PX4 itself needs about 11 s to follow such a step. The ticks always use the computer's steady clock.

## When PX4 starts again

Its map is a new one then, so the mission ends. The core learns it from `Status.boot`, which the node counts:

- **On a real drone** from PX4's raw clock. `timesync_status` gives a reading of it, and "now minus that reading" is the moment when PX4 started. If that moves later by more than 2 s, PX4 has started again. A step of the wall clock cancels out. Normally it only moves by the delay of a message. A message would have to be 2 s late to look like a restart, and after 0.5 s without a position the flight is over anyway. Tested with simulated clocks only, not yet with a flight controller.
- **In simulation** `timesync_status` is silent. PX4 remembers for as long as it runs why it last armed, so an arming reason that returns to "none" means a new PX4. So do stamps that run backwards by more than 2 s, which is a restart of the whole simulator. Tried in the simulator: a new PX4 in the same Gazebo goes on with the same clock, its arming reason is 0, and the mission ended with `MAP_LOST`. A new PX4 before the first arming is missed. The drone has not moved by then.

## When it fails

An exception in any callback is logged and ends the process at once, without tidying up. PX4 lands about 1 s later. This includes exceptions that ROS would otherwise log and forget. After a start the node is silent until PX4 has reported landed and disarmed for 5 s.

## Numbers of a vehicle

Each field of `Numbers` in `flight_types.py` is a ROS parameter with the same name, fixed at the start. Pass only what differs. For `mission_dead_after` and `hover_limit`, 0 turns the limit off.

## Where was the drone when this image was taken?

`ImagePose` in `image_pose.py` answers that. It gives the transform from the camera to `mission` at the time of the image, or raises `NoPose` and says why: no pose from that time, a pose that PX4 marked as invalid, or a jump of the map less than 0.1 s away. Keep only places in `mission`: that frame moves with each jump, so what was worked out before a jump stays right. It answers at the earliest 0.1 s after the image, because a jump may still be on its way.

## Flying it in the simulator

```bash
tools/demo dev-build --platform-dev
tools/demo up flight_report --platform-dev
tools/demo flight-report --next leg
tools/demo down
```

Besides the report's own trials (`leg`, `cancel`, `climb`, `descend`) there are `tour`, `takeover` and `killed`, described in `tools/flight_trial_next.py`. The script stops today's adapter and does not start it again, so start the demo again afterwards.
