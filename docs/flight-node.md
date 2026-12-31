# The flight node

`flight_node` flies the drone as the [flight behaviour](flight-behaviour.md) says. `demo.launch.py` starts it. Never run two at once: PX4 cannot tell them apart.

`flight_node` is thin. It turns PX4's messages into the words of `flight_core.py`, gives them to it one at a time, PX4's in the order they arrived, and sends what it answers. It decides nothing about flying. Its messages are in the package `flight_interfaces`.

| File in `px4_flight_adapter` | What it does |
|---|---|
| `flight_core.py`, `flight_types.py` | Every flight decision. No ROS |
| `flight_node.py` | Topics, services, actions, the 20 ticks a second |
| `flight_messages.py`, `frames.py` | Translation of messages and frames |
| `flight_time.py` | The clocks, and whether PX4 has started again |
| `image_pose.py` | For other programs: where the drone was when an image was taken |

## What it publishes

The actions, services and topics are in [section 8 of the contract](flight-behaviour.md#8-messages). In detail:

- **`flight/state`**: on every change, and at least five times a second, also when the simulator stands still. The header is **the time when PX4 measured the newest position in it**, the same as in `flight/odometry`, and not the time of publication. Without a position it is 0.
- **`flight/odometry`**: PX4's pose, stamped with the moment PX4 measured it. Up to 100 a second.
- **`flight/goal`**: where the running `Takeoff` or `GoTo` leads, in `mission`, with each `flight/state`. For people who watch: no program may steer by it. Nothing comes while no such goal runs.
- **TF**: `map` → `base_link`, `body_level`, `mission` and `takeoff`, in one message with each pose. `mission` and `takeoff` exist only during a mission.
- **To PX4**: the heartbeat, and either `goto_setpoint` or, for three messages after a position jump, `trajectory_setpoint`. PX4's heartbeat message has no value of its own for a goto: both kinds are position control, so both are announced as `position`. A command (`vehicle_command`) never leaves within 0.03 s of anything else.

What is not known is NaN or "not valid", never zero. A pose that PX4 marks as invalid is published with NaN and without TF. PX4 sends poses twice as often as the position message that reports a jump, so a pose waits for that message, up to 20 ms. If the map jumped between the two position messages around it, nobody can tell to which side it belongs, and it is dropped. If a mission began or ended between them, the pose is sent without `mission` and `takeoff`.

A measurement keeps the ROS time that it was first published with, also in the final pose of a goal, and when the wall clock is set in between.

## What it needs from PX4

`/fmu/out/`: `vehicle_status`, `vehicle_land_detected`, `vehicle_local_position`, `vehicle_odometry`, `vehicle_command_ack`, `estimator_status_flags`, `failsafe_flags` and `battery_status`.

`/fmu/in/`: `offboard_control_mode`, `goto_setpoint`, `trajectory_setpoint`, `vehicle_command`.

All of them are in PX4 v1.18's own topic list. `UXRCE_DDS_SYNCT` must be 0, see below.

## Time

**Flight time is PX4's own clock.** All limits count in it. A stamp of PX4 is never corrected: its flight time is the stamp plus one constant, which only changes when PX4 starts again. So two messages keep their order and their distance, whatever the clocks do.

| | In simulation (`use_sim_time`) | On a real drone |
|---|---|---|
| What the constant is | 0. A new PX4 goes on with the simulator's clock | Chosen at each start of PX4, so that flight time goes on |
| Where "now" comes from | The simulator's clock, because PX4 runs on it. Recorded: PX4's stamps are within 8 ms of `/clock` | Estimated, see below |
| Stamps of our messages | The simulator's clock | The computer's wall clock |

**"Now" on a real drone** is the computer's steady clock (`CLOCK_MONOTONIC_RAW`), set by the message of PX4, of any kind, that had the smallest delay so far. When a faster one arrives, "now" moves forward and all data looks a little older. It never moves back. Between two such messages it runs 0.1 ms in a second slower than the computer's clock, because that clock may be the faster one of the two. Before the first status there is nothing to compare with: the node is not ready, and silent.

Those 0.1 ms are for two crystals that are each wrong by 50 millionths, in opposite directions. A [common limit for a crystal](https://grouper.ieee.org/groups/802/1/files/public/docs2021/60802-McCormick-Osc-Stability-0321-v02.pdf) is 20 millionths, and [warming up](https://ntp.org/ntpfaq/NTP-s-sw-clocks-quality) adds about one for each degree. The computer that this was written on is off by 15. If the two clocks are further apart than the allowance and the computer's is the faster one, data slowly looks too old: at twice the allowance by 0.12 s in 20 minutes, and after more than an hour the node falls silent. That is the safe side.

Nothing that sets the wall clock matters, not a step and not a slow correction. Linux's usual steady clock would follow a slow correction, by up to 8 % with chrony.

**PX4 must send its own clock as it is: `UXRCE_DDS_SYNCT=0`.** In simulation, startup [sets it](px4-settings.md). PX4's default is 1, and a change needs a restart of PX4. With 1, PX4 mixes its guess of our wall clock into every stamp. The node sees such stamps, never becomes ready, and names the setting as the reason.

What we send to PX4 has the timestamp 0. PX4 then puts in the moment of arrival. That holds for all four messages, because PX4 reads every message with the same template. PX4 therefore cannot see how old our messages are: if the line to it is slow, it notices our silence later by that much. A program that sends PX4 something with a time of measurement, such as a position from a camera, must convert that time to PX4's clock itself.

**What nobody can see here:**

- A delay that every message has had since the start. All data is then older by that much than it seems. At 2 m/s, 0.2 s of it are 0.4 m, the whole tolerance of an arrival or of a level leg. At 5 m/s 0.08 s are enough. One message without the delay corrects it.
- A delay that grows by less than 0.1 ms in a second. In a flight of 20 minutes that hides at most 0.12 s, or 0.24 s if the computer's crystal is slow and PX4's fast, both by 50 millionths.

A delay that grows faster, as on a serial line that is full, counts as the age of the data. At 0.5 s the position is too old, and the flight ends in silence.

The node ticks 20 times a second on the simulator's clock with `use_sim_time`, otherwise on the computer's steady clock. A separate steady timer in simulation keeps sending state and checking for a stopped clock without sending flight ticks. One that had to wait for more than 0.2 s sends no heartbeat: what stands in line behind it may be the end of the mission.

## When PX4 starts again

Its map is a new one then, so the mission ends. Nothing that the old one said counts any more: position, landed, heading, battery and waiting poses are forgotten. The first three have to come again before a mission can begin. The battery does not: as after any start, a level that nobody has reported yet is no reason to refuse, and PX4 checks its battery itself before it arms. The core learns it from `Status.boot`, which the node counts. The rule is the same in simulation and on a real drone. PX4 has started again

- when `latest_arming_reason` returns to "none". PX4 remembers it for as long as it runs; or
- when the stamp of a `vehicle_status` is older than the one before it.

**What the old PX4 sent can still come after that status**, because topics have no order among each other. Such messages are dropped, also for the poses and the alignment. In simulation, where the clock goes on, they are older than the status. On a real drone the new clock begins at 0, so they lie far ahead: more than 1 s ahead of "now" only a status is believed.

**One such status is enough.** A late message cannot look like it. PX4 sends all its topics through one numbered stream ([`dds_topics.h.em`](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/uxrce_dds_client/dds_topics.h.em), `uxr_prepare_output_stream` with `best_effort_stream_id`), and the agent drops whatever has a lower number than the last one ([`InputStream.hpp`](https://github.com/eProsima/Micro-XRCE-DDS-Agent/blob/v2.4.3/include/uxr/agent/client/session/stream/InputStream.hpp), `BestEffortInputStream`). From the agent to this node, DDS keeps the order of one sender. What could look like a restart and is none: two flight controllers that send on the same topics, or a PX4 whose stamps change from a wall clock to its own. In both cases ending the mission is right.

Tried in the simulator: a new PX4 in the same Gazebo goes on with the same clock, its arming reason is 0, and the mission ended with `MAP_LOST`. On a real drone this is tested with simulated clocks only, not yet with a flight controller.

What this misses: a new PX4 that is first heard when its clock is already past the old one's, if the old one had never armed. Nothing has flown then. In simulation nothing else changes. On a real drone its messages look old, and the node stays "not ready: no new position from PX4". Start the node again.

## Orders

Goals, cancels, the three services and `flight/mission_progress` have a queue without a fixed length. ROS's usual one keeps ten requests and drops the oldest without a word. Only the computer's memory bounds ours: 100,000 waiting requests were kept in a test. If the node cannot keep up with what arrives, PX4's messages wait in the same line. Ticks wait there, too, so the heartbeats stop, and PX4 lands.

**Too many goals at once.** More than 50 new goals between two ticks mean that a program has gone wrong. From the 51st on, each is refused at once with `NOT_READY` and a sentence, until a tick has come in time again. One goal takes about 0.8 ms, so 50 of them hold up the end of a mission by about 40 ms. The refusals keep the core out of it. They do not save much time, because most of it is spent in ROS: the end of a mission behind 3,500 goals waits for about half a second, and PX4 lands the drone by itself. Such a refused goal does not count in `last_sequence`.

**The sender has a queue of its own, for the answers.** With ROS's usual ten, a program with more than ten open requests to one service can lose the answers to the oldest ones. The requests themselves arrive.

A cancel belongs to the goal it names. If that goal is over already, the cancel is accepted and changes nothing, also when another goal has the same number.

## When it is stopped

From the moment of Ctrl-C or a termination signal, nothing is sent to PX4 any more. The running callback ends, and then the node, with exit code 0. In the air that means silence, and PX4 lands.

## When it fails

An exception in any callback is logged and ends the process at once, without tidying up. PX4 lands about 1 s later. This includes exceptions that ROS would otherwise log and forget. After a start the node is silent until PX4 has reported landed and disarmed for 5 s.

## Numbers of a vehicle

Each field of `Numbers` in `flight_types.py` is a ROS parameter with the same name, fixed at the start. In the demo they come from the [vehicle file](vehicles.md#numbers-for-flying): `flight_parameters()` in [`vehicle.py`](../src/px4_flight_adapter/px4_flight_adapter/vehicle.py) makes the parameters from it and has the table of the names. In `allowed_space`, `low_height_m`, `low_sideways_m` and `low_speed_m_s` become `low_height`, `low_sideways` and `low_speed`. All three are vehicle safety limits that `BeginMission` cannot change. The node uses SI units, so degrees become radians there. A launch file of your own can call the same function.

Without a vehicle, the node has the numbers of the x500, so pass only what differs. An unknown name is refused. For `mission_dead_after` and `hover_limit`, 0 turns the limit off. A number that is negative or not finite is refused, and so is a speed of 0, or a `tolerance` above `max_tolerance`: the node ends at once and names it. `use_sim_time` is fixed at the start, too.

## Where was the drone when this image was taken?

`ImagePose` in `image_pose.py` answers that. It gives the transform from the camera to `mission` at the time of the image, or raises `NoPose` and says why: no two transforms from that time at most 0.1 s apart, a position that PX4 marked as invalid, no mission or two of them, or a jump of the map 0.1 s away or less. It reads TF and `flight/state` and compares the times when the positions were measured, so it does not matter which of the two arrives first. The camera must be fixed to the drone. Keep only places in `mission`: that frame moves with each jump, so what was worked out before a jump stays right. It answers when a state from 0.1 s after the image is there, because a jump may still be on its way. That takes up to 0.3 s. One message that comes too late is ignored. After two in a row everything from before is forgotten, except where the camera sits: either the clock was set back, or a message that was faster than all before it has moved "now" forward.

## Flying it in the simulator

```bash
tools/demo dev-build --platform-dev
tools/demo up flight_report --platform-dev
tools/demo flight-report leg
tools/demo down
```

The report judges `leg`, `cancel`, `climb`, `descend` and, at the default speeds and to the end, `up`, `down`, `flat` and `steep`. Then there are `tour`, `replace`, `takeover` and `killed`, described in `tools/flight_trial.py`. After `killed`, start the demo again.
