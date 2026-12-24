# The new flight node

> **Not in use yet.** `flight_node` runs the [agreed flight behaviour](flight-behaviour.md). No launch file starts it. Until the switch-over (issue #92), today's adapter flies the drone, as the [flight control boundary](control-boundary.md) says. Never run both at once: PX4 cannot tell them apart.

`flight_node` is thin. It turns PX4's messages into the words of `flight_core.py`, gives them to it one at a time, PX4's in the order they arrived, and sends what it answers. It decides nothing about flying. Its messages are in the package `flight_interfaces_next`, which gets the name `flight_interfaces` at the switch-over.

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

`/fmu/out/`: `vehicle_status`, `vehicle_land_detected`, `vehicle_local_position`, `vehicle_odometry`, `vehicle_command_ack`, `estimator_status_flags`, `failsafe_flags` and `battery_status`.

`/fmu/in/`: `offboard_control_mode`, `goto_setpoint`, `trajectory_setpoint`, `vehicle_command`.

All of them are in PX4 v1.18's own topic list. `UXRCE_DDS_SYNCT` must be 0, see below.

## Time

| | In simulation (`use_sim_time`) | On a real drone |
|---|---|---|
| Flight time, for all limits | The simulator's clock | The computer's steady clock, `CLOCK_MONOTONIC_RAW` |
| Stamps of our messages | The simulator's clock | The computer's wall clock |
| PX4's stamps | The simulator's clock, because PX4 runs on it. Recorded: within 8 ms of `/clock` | The time since PX4 started. `flight_time.py` turns it into flight time |

**PX4 must send its own clock as it is: `UXRCE_DDS_SYNCT=0`.** The simulator has that already. PX4's default is 1, and a change needs a restart of PX4. With 1, PX4 mixes its guess of our wall clock into every stamp. The node sees such stamps, never becomes ready, and names the setting as the reason.

"Now minus the stamp" of a message that has just arrived is the moment when PX4 started, plus the delay of that message. The node takes the smallest one of all status messages. It lets it grow by 0.2 ms in a second, because no two clocks run equally fast. So a message that comes late looks as old as it is. Nothing that sets the wall clock matters, not a step and not a slow correction. Linux's usual steady clock would follow a slow correction, by up to 8 % with chrony, and then fresh data would look old.

What we send to PX4 has the timestamp 0. PX4 then puts in the moment of arrival. That holds for all four messages, because PX4 reads every message with the same template. PX4 therefore cannot see how old our messages are: if the line to it is slow, it notices our silence later by that much. A program that sends PX4 something with a time of measurement, such as a position from a camera, must convert that time to PX4's clock itself.

**What nobody can see here:**

- A delay that every message has had since the start. All data is then older by that much than it seems. At 2 m/s, 0.2 s of it are 0.4 m, the whole tolerance of an arrival or of a level leg. At 5 m/s 0.08 s are enough. One message without the delay corrects it.
- A delay that grows by less than 0.2 ms in a second, or stays the same for very long. A steady 0.5 s is forgotten after about 42 minutes.

A delay that grows faster, as on a serial line that is full, counts in full as the age of the data. At 0.5 s the position is too old, and the flight ends in silence.

The ticks always use the computer's steady clock.

## When PX4 starts again

Its map is a new one then, so the mission ends. The core learns it from `Status.boot`, which the node counts. The rule is the same in simulation and on a real drone. PX4 has started again

- when the stamps of `vehicle_status` run backwards, twice in a row. One alone could be a message out of order; or
- when `latest_arming_reason` returns to "none". PX4 remembers it for as long as it runs.

Tried in the simulator: a new PX4 in the same Gazebo goes on with the same clock, its arming reason is 0, and the mission ended with `MAP_LOST`. On a real drone this is tested with simulated clocks only, not yet with a flight controller.

What this misses: a new PX4 that is first heard when its clock is already past the old one's, if the old one had never armed. Nothing has flown then. In simulation nothing else changes. On a real drone its messages look old, and the node stays "not ready: no new position from PX4". Start the node again.

## Orders

Goals, cancels, the three services and `flight/mission_progress` have a queue without a fixed length. ROS's usual one keeps ten requests and drops the oldest without a word. Only the computer's memory bounds ours: 100,000 waiting requests were kept in a test. If the node cannot keep up with what arrives, PX4's messages wait in the same line. On a real drone they are too old by then, and the core falls silent, so PX4 lands.

**The sender has a queue of its own, for the answers.** With ROS's usual ten, a program with more than ten open requests to one service can lose the answers to the oldest ones. The requests themselves arrive.

A cancel belongs to the goal it names. If that goal is over already, the cancel is accepted and changes nothing, also when another goal has the same number.

## When it is stopped

After Ctrl-C or a termination signal the running callback ends, and then the node, with exit code 0. In the air that means silence, and PX4 lands.

## When it fails

An exception in any callback is logged and ends the process at once, without tidying up. PX4 lands about 1 s later. This includes exceptions that ROS would otherwise log and forget. After a start the node is silent until PX4 has reported landed and disarmed for 5 s.

## Numbers of a vehicle

Each field of `Numbers` in `flight_types.py` is a ROS parameter with the same name, fixed at the start. Pass only what differs. For `mission_dead_after` and `hover_limit`, 0 turns the limit off. A number that is negative or not finite is refused, and so is a speed of 0: the node ends at once and names it. `use_sim_time` is fixed at the start, too.

## Where was the drone when this image was taken?

`ImagePose` in `image_pose.py` answers that. It gives the transform from the camera to `mission` at the time of the image, or raises `NoPose` and says why: no two poses from that time at most 0.1 s apart, a pose that PX4 marked as invalid, no mission or two of them, or a jump of the map 0.1 s away or less. The camera must be fixed to the drone. Keep only places in `mission`: that frame moves with each jump, so what was worked out before a jump stays right. It answers at the earliest 0.1 s after the image, because a jump may still be on its way.

## Flying it in the simulator

```bash
tools/demo dev-build --platform-dev
tools/demo up flight_report --platform-dev
tools/demo flight-report --next leg
tools/demo down
```

Besides the report's own trials (`leg`, `cancel`, `climb`, `descend`) there are `tour`, `takeover` and `killed`, described in `tools/flight_trial_next.py`. The script stops today's adapter and does not start it again, so start the demo again afterwards.
