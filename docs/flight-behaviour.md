# Flight behaviour

This is the contract (issue #86, approved 2026-12-23, wording completed 2026-12-24). [`flight_node`](flight-node.md) keeps it. A change of the flight behaviour changes this page first.

What the drone does in the air, in every situation, and the messages that ask for it. The numbers come from [measurements in simulation](flight-behaviour-measurements.md).

Three programs matter here:

- the **mission program** runs the behaviour tree and decides where to go;
- the **flight adapter** turns goals into PX4 commands. It is the only program that commands PX4;
- **PX4** stabilises the drone and has its own failsafes. They always win.

## 1. Rules that hold everywhere

1. **One commander.** Only the current mission may move the drone, and only through the adapter.
2. **Takeover means silence.** When a pilot or a PX4 failsafe takes control, the adapter stops sending anything: no movement, mode or land command, and no Offboard heartbeat. The mission ends. The adapter stays silent until the drone is landed and disarmed and a new mission starts, even if PX4 returns to Offboard by itself.
3. **Stop means brake, then hold.** Cancelling a goal, or a goal that fails, never lands the drone by itself.
4. **Every landing we start brakes first**, then uses PX4's Land mode.
5. **A refused goal does not touch the current motion.** It continues, and the refusal carries a code and a sentence.
6. **Nothing hovers for ever by accident.** Waiting without a goal has a limit (section 6). A mission that wants to hover without a limit says so, with `Hold`.
7. **After a mission ends, it can never take off again.** A new flight needs a new mission. The adapter remembers an order to end before it looks at anything else, so nothing that happens at the same time can swallow it.
8. **Landed and disarmed** is decided from fresh PX4 data alone. It never needs a position.

## 2. On the ground

| State | Meaning | Needs |
|---|---|---|
| Safe | Landed and disarmed | Fresh PX4 data. No position |
| Can be prepared | A mission may start and may ask for takeoff | Safe, a valid position, a heading that PX4 has aligned (`cs_yaw_align`), and no arm command still open. PX4's "heading good for control" is not required: with a compass it only comes above about 1.5 m |
| Ready to arm | PX4 accepts arming | PX4's own checks pass with Offboard selected. Reached only while preparing |

`VehicleState` says in words why the drone cannot be prepared, or, while preparing, why PX4 will not arm.

**Preparing** happens inside `Takeoff`, so the normal mission command works after any landing and after a restart of the adapter, whatever mode PX4 was left in:

1. Send only the Offboard heartbeat, for at least 1.2 s.
2. Select Offboard while disarmed, and wait until PX4 reports it.
3. Wait for PX4's checks to pass. If steps 2 and 3 take more than 10 s, the goal fails with PX4's state in the message.
4. Send a goal at the present position, arm while it keeps being sent, and climb once PX4 reports armed.

This order needs no global position. PX4's Hold mode does need one, so the adapter never relies on Hold.

**A command leaves alone.** Nothing else goes to PX4 within 0.03 s of real time before or after a command: Offboard, arm, disarm or land. The heartbeat pauses for that one moment, and PX4 allows 1 s. A drone that has finished braking to land sends nothing more until the command to land has left. The link to PX4 is allowed to lose messages, and two that leave together can overtake each other: PX4 then drops the older one without a word. A lost heartbeat or goal comes again with the next tick. A command does not, because a repeated one could act against a pilot. This makes a loss very unlikely, not impossible, so an answer that does not come is still handled:

**An open arm command.** An arm command that got no answer within 5 s, and was not followed by an armed status, may still take effect. The goal fails, the mission ends, and the adapter stops all output. While PX4 reports disarmed, it sends a normal (never forced) disarm each second. That command carries its own sender number, so its answer cannot be confused with the answer to "arm". PX4 drops messages on this link that arrive out of order, so an accepted disarm, followed by fresh "landed" and "disarmed" reports, proves that the arm command is no longer on its way. This holds because one program sends both over one connection. If that connection is interrupted in between, the disarm is sent and answered again. Time alone never closes it. If PX4 reports armed instead, the phase becomes *handed over*.

**If somebody else armed while our arm command was open**, the adapter sends no disarm by itself, not even after they have landed, because that could stop a pilot who is arming again. The next mission that asks to start is refused with "clearing an old arm command, try again", and only that request causes one disarm. Once it is settled as above, the next request can start.

**After the adapter starts**, the phase is *handed over*: silent, until PX4 has reported landed and disarmed for 5 s without a break. It sends no disarm of its own, because that could stop a pilot who has just armed.

**Choosing a mode on the ground ends the mission**, as it does in the air. The drone does not take off again by itself: the mission must be started again. What counts is that the *selected* mode changes to another one than Offboard or Land while the drone is disarmed. Land does not count, because the adapter's own Land command can arrive just after PX4 has disarmed. PX4 v1.18 never changes the selected mode by itself. As it disarms, it goes back to the last selected mode that allows arming, which is our Offboard after a flight of ours. The mode that PX4 is *in* says nothing here, and neither does the mode that was selected before the mission: a switch that never moves ends nothing.

**Arming that the adapter did not ask for** is a takeover too. PX4 says why it armed: a radio switch or stick is never ours, also while Offboard is selected and our own arm command is open.

## 3. Goals

| Goal | What happens | Succeeds when |
|---|---|---|
| `Takeoff` | Prepares, arms, climbs straight up from where it stands. Does not turn while touching the ground, then keeps its heading | PX4 reports it is off the ground, and it has arrived above its starting place and stays so for the settle time |
| `GoTo` | Flies a straight, smooth line to a point, within the limits | It has arrived and stays so for the settle time |
| `Hold` | Brakes, then stays where it stopped, for a stated time or until something else ends it | It has stayed slow for the whole time. If it gets fast again, the time starts afresh. Without a time it never succeeds by itself |
| `Land` | Brakes, then PX4 lands it straight down | Landed and disarmed |

- **A `GoTo` that moves sideways and in height ends both movements together.** PX4 keeps two speeds and no line. So the adapter lowers the speed of the movement that would end first: over 12 m with 5 m of height at the default speeds, it climbs with 0.83 instead of 1 m/s.
    - The speeds of the goal, or the defaults, are limits. No limit is exceeded, and the leg takes as long as before.
    - It is worked out from where the drone is, again and again on the way. So it also holds after a position jump, after a gust of wind, and for a goal that replaces another one in flight.
    - On a leg that is almost level or almost vertical, the small movement gets a small speed, but never less than 0.02 m/s. If the drone is pushed away from the line, that speed rises with what is left to go.
- **Arrived** means inside the tolerance, slow, and at the requested heading if one was given.
- **Slow** means total speed below 0.3 m/s.
- **Braking** means flying to a stopping point, worked out once when braking begins:
    - sideways: the present position, plus the sideways velocity times (sideways speed / 6 + 0.6 s), for the x500;
    - height: the present height. The drone may pass it a little and come back. Aiming further down could mean aiming below the ground;
    - without a speed limit of our own, because PX4 brakes harder that way. PX4's own limits still hold;
    - facing as before.
- **Stopping comes before the edge of the allowed space.** A stopping point may lie outside it. A new goal may not.
- **A new accepted goal ends the braking at once**, except when braking to land, and except a `Hold`, which takes the braking over.
- **Measured from level flight at 3 m/s:** 3.5 m, 17° of tilt, and a swing back of about 0.2 m. With 0.4 s instead of 0.6 it is asked to stop shorter than it can: it passes the point and swings back 0.4 m, and 0.7 m from 5 m/s ([measurements](flight-behaviour-measurements.md#how-far-ahead-the-stopping-point-lies)). Aiming at the present position swung back almost 3 m. Asking for zero speed stopped shorter, but tilted 31° at 5 m/s. Braking out of a climb or a descent took about as long: 3.7 and 3.4 m. Braking while it was still speeding up took longer: about 4.6 m from 2.5 m/s in eight flights, and 5.1 m once. In wind (steady 5 m/s, gusts of 2 to 8 m/s) it took 3.5 to 3.6 m, with up to 20° of tilt and up to 0.6 m off the line.
- **Braking ends** the first moment the drone is slow, or after 10 s. Then it holds where it is, or the adapter asks PX4 to land if it was braking to land. Strong wind can delay that request but never prevent it.
- **`Takeoff` needs at least the vehicle's minimum takeoff height** (1 m on the x500) above the ground at this takeoff. The target must also lie in the allowed space. The [mission program checks fixed heights before flight](mission-framework.md#what-is-checked-before-takeoff).
- **`Hold` needs either a duration or `until_replaced`.** With neither or both it is refused, so a forgotten field never becomes an endless hover.
- **`Hold` with `until_replaced`** never succeeds by itself. It ends when another goal replaces it, when it is cancelled, or by an event in section 4 that ends a `Hold`: takeover, critical battery, lost data, a large or missed position jump, "land now", mission end, or a dead mission program. It has no timeout, and the hovering limit does not run during a `Hold`. It is refused on a vehicle where the limit for a dead mission program is turned off, because then nothing would end it after a crash.
- **A `Hold` sent while the drone is hovering, holding or braking keeps the point it already has**, and a braking limit that is already running. Only its duration starts afresh, once the braking has ended. Repeating it does not make the drone creep. A `Hold` that replaces a `GoTo` starts braking normally.
- **`Land` cannot be interrupted by the mission** and has no timeout: giving up on a landing makes no sense. After 60 s it logs an error and continues. A tree that may need to abort descends with `GoTo` first.
- **After an ordinary `Land`** the mission is still active and may take off again.
- **When a goal ends and no other follows**, the drone hovers.
- **A goal without a timeout** gets twice the time its distance, climb and turn need at the chosen speeds, plus the settle time and 10 s. For `Takeoff` this starts when PX4 reports armed. Preparing has its own 10 s.

- **A `Hold` with a duration** gets twice that duration and 10 s, from when the braking is over at the latest. If the drone never stays slow for long enough, for example in strong wind, the goal fails with `TIMEOUT`, the drone keeps hovering, and the tree decides.

### Replacing and cancelling

- An accepted `GoTo`, `Hold` or `Land` **replaces** the current motion. The old goal ends with `REPLACED`. The drone does not stop in between.
- `Takeoff` is replaced only by `Land`.
- **Cancelling** uses the normal ROS action cancel. It belongs to one goal, so a late cancel cannot stop the goal that replaced it. It is answered **at once**, when braking begins, so the tree never waits. The next goal may arrive during the braking.
- **Every goal carries the mission ID and a sequence number**, starting at 1 and always growing, shared by all four goal types. The adapter remembers the highest number it has seen in the current mission, also from refused goals, and refuses anything not higher. Only the goals of a flood do not count: more than 50 between two ticks are refused unread. A goal with another mission's ID does not count. A late goal therefore cannot win.
- **A cancelled goal cannot start later.** The mission program's sign of life carries `cancelled_through`: every goal up to that number is cancelled, including one still on its way. It is repeated with every tick, so a lost message or a lost reply does no harm. A goal with a higher number is not affected. The shared node base fills it in, not each node.
- **Refusing** is done by accepting the ROS goal and ending it at once with a code and a sentence, because a plain ROS rejection cannot carry a reason.

### Frames

A goal without a frame is refused. A frame is turned into a position once, when the goal is accepted.

| Frame | Origin | Axes |
|---|---|---|
| `mission` | Where the drone stood when the mission began | x east, y north, z up |
| `takeoff` | The same point | x along the drone's heading at that moment, y left, z up |
| `body_level` | The drone, when the goal is accepted | x forward, y left, z up. Never tilts with the drone |

`mission` and `takeoff` stay the same for the whole mission, also after a second takeoff. For `body_level` the goal must have a time stamp less than 0.5 s old. A missing stamp, or one in the future, is refused. A position taken from an older image is first converted to `mission`, using the drone's pose at the time of the image.

### Heading

| Mode | Behaviour |
|---|---|
| Keep (default) | Holds the last commanded heading. If there is none, the current one |
| Angle | Turns to an angle in the goal's frame, anticlockwise from its x axis |
| Face a point | Turns towards a fixed point, given with its own frame. Updated along the way. Within 0.5 m sideways of the point it keeps its heading, so flying over a marker does not spin the drone |
| Face the path | Looks along the line of flight. For legs shorter than 0.5 m sideways, keeps the heading |

### Limits

Four layers: PX4, vehicle, mission, goal. Each may only be stricter than the one before.

- A target outside the allowed space, or a speed above the limit, is **refused** and the message names the limit. The same holds for a mission that asks for more than the vehicle allows. Nothing is quietly reduced.
- The allowed space is a cylinder around the start point with a lowest and highest height, so a straight line between two allowed points stays inside. `Takeoff` is checked against the highest height too.
- If a `GoTo` begins or ends below `low_height` (1 m), its target must be within `low_sideways` (1 m) horizontally of the drone at acceptance, even when replacing a goal. Otherwise climb first or come closer first. The adapter never climbs by itself; the tree's [`GoTo`](mission-framework.md#flight-nodes) asks it to. This limits the target distance. Momentum and wind can carry the drone farther.
- If a `GoTo` **ends below** `low_height`, it is also refused while the drone moves sideways faster than `low_speed` (0.5 m/s), is braking, or has a running `GoTo` whose target is more than `low_sideways` away horizontally. These extra checks never prevent a climb to `low_height` or higher. The vehicle sets all three limits.
- A refusal returns `OUTSIDE_LIMITS` and leaves the old motion running. Before going low from a fast leg, send `Hold`, wait until steady, then ask for the low goal. A timed `Hold` ends only after the drone stayed slow for all of it. If the target is still too far away, approach above `low_height` first. For long legs allow about `low_height` plus arrival tolerance (1.4 m by default), because a goal at 1 m can succeed slightly below it.
- If a `GoTo` changes height by no more than its arrival tolerance, its vertical speed must respect both the climb and the descent limit.
- A goal without a speed gets the default speed, or the mission's limit if that is lower.
- The limit is what we command. A small overshoot is allowed and measured. The adapter never asks for more speed while braking; section 7 gives the tolerance for the measured speed.
- These limits check goals. They exist beside PX4's own limits and do not replace them. **They are not a fence.** Nothing stops the drone if wind pushes it out, unless PX4's own geofence is switched on, and by default it is not.

### Acceleration, tilt and turning

A goal can only carry speeds, because PX4's goal message has no field for anything else. How hard the drone may accelerate, tilt and turn is therefore set **in PX4 itself**. The vehicle file states it in plain units, and one place in our code translates it to PX4's settings:

| Vehicle file | PX4 setting | PX4's default |
|---|---|---|
| Sideways speed for goals | `MPC_XY_CRUISE` | 5 m/s |
| Climb and descent speed for goals | `MPC_Z_V_AUTO_UP`, `MPC_Z_V_AUTO_DN` | 3 and 1.5 m/s |
| Sideways acceleration | `MPC_ACC_HOR` | 3 m/s² |
| Upward and downward acceleration | `MPC_ACC_UP_MAX`, `MPC_ACC_DOWN_MAX` | 4 and 3 m/s² |
| Smoothness (jerk) | `MPC_JERK_AUTO` | 4 m/s³ |
| Largest tilt | `MPC_TILTMAX_AIR` | 45° |
| Turn speed and turn acceleration | `MPC_YAWRAUTO_MAX`, `MPC_YAWRAUTO_ACC` | 60°/s and 20°/s² |

- **The vehicle owns these values, not the mission.** A mission may only ask for lower speeds. PX4 then lowers the acceleration in proportion: at 2 m/s out of 5 it accelerates with 1.2 instead of 3 m/s². Only while slowing down from above the requested speed does it keep the full 3 m/s².
- **They are written while disarmed, before a mission, and read back.** Reading back happens after PX4 has settled, because PX4 may change some of them itself, for example through `SYS_VEHICLE_RESP`, `MPC_XY_VEL_ALL` or `MPC_Z_VEL_ALL`. A value that differs stops the start with a clear message. They are never changed in flight or by a mission: PX4 keeps them after power-off, some also apply to a pilot, and a program that dies halfway would leave a different drone behind.
- **In simulation** the startup [writes and checks them](px4-settings.md). **On a real drone** a person [loads them from a file](first-real-flight.md#px4s-settings) and compares them. No program writes or checks them there yet ([#147](https://github.com/edra-unb-fga/workspace-template/issues/147)).
- **ROS cannot read a PX4 setting or give it a value.** The link we use does not offer it. On a real drone this needs a MAVLink connection beside it. **But a ROS program can send vehicle commands that make PX4 change its settings itself.** `VEHICLE_CMD_PREFLIGHT_STORAGE` resets all of them to PX4's defaults while the drone is disarmed, and `VEHICLE_CMD_DO_AUTOTUNE_ENABLE` replaces controller gains. Our programs never send either, and no other program may.
- **Braking belongs to these values.** The formula in section 3 was measured with PX4's defaults. A vehicle with other values repeats that measurement, and keeps its own braking numbers in its file.
- **Rotation rates and controller gains** stay with PX4's airframe. They are tuning, not limits for a mission.

## 4. What happens when

**Phases.** *Idle*: no mission, on the ground. *Waiting*: mission active, on the ground. *Preparing*: `Takeoff` accepted, arm not sent. *Taking off*: arm sent, until the height is reached. *Moving*: a `GoTo`. *Holding*: a `Hold`. *Hovering*: in the air with no goal, braking or standing. *Landing*: braking to land, then PX4 Land. *Handed over*: the adapter is silent and the drone is not known to be landed and disarmed.

**When several things happen at once:**

- **The numbers of a position jump are corrected first, always.** This is bookkeeping only: it sends nothing and does not compete with the rest.
- **Orders to end the mission and cancelled goal numbers are remembered next**, whichever event wins.
- Then the highest of these wins: 1. takeover, then critical battery; 2. PX4 data lost; 3. landed and disarmed; 4. position lost; 5. land now or mission end; 6. large position jump; 7. mission program dead; 8. hovering too long; 9. the current goal succeeds, is cancelled, or takes too long, in that order; 10. a new goal.
- **Only events that change something take part.** A cell that says *normal*, *note*, *not ready* or *never* does not hold up the others. A waiting drone is always landed and disarmed and can still take off, and a flat battery does not stop *handed over* from ending.

| Event | Idle | Waiting | Preparing | Taking off | Moving | Holding | Hovering | Landing | Handed over |
|---|---|---|---|---|---|---|---|---|---|
| Takeover by a pilot or PX4 | SILENT | SILENT | SILENT | SILENT | SILENT | SILENT | SILENT | SILENT | note |
| Battery critical | not ready | not ready | fail, ground | SILENT | SILENT | SILENT | SILENT | SILENT | note |
| PX4 data lost, or the simulator clock stopped | not ready | not ready | fail, ground | SILENT | SILENT | SILENT | SILENT | SILENT | note |
| Landed and disarmed | normal | normal | normal | fail, ground* | END, ground | END, ground | END, ground | done | release |
| Position, height or speed lost | not ready | not ready | fail, ground | SILENT | SILENT | SILENT | SILENT | SILENT | note |
| Land now | note | end | end | LAND | LAND | LAND | LAND | final | refuse |
| Mission end (finished or cancelled) | note*** | end | end | LAND | LAND | LAND | LAND | final | note*** |
| Position jump that was missed | end | end | end | LAND | LAND | LAND | LAND | final | note |
| Large position jump | shift | shift | shift | shift, fail, hover** | shift, fail, hover | shift, fail, hover | shift | shift | shift |
| Small position jump, or any heading jump | shift | shift | shift | shift | shift | shift | shift | shift | shift |
| Mission program dead | never | end | end | LIMIT | LIMIT | LIMIT | LIMIT | final | never |
| Hovering too long | never | never | never | never | never | never | LIMIT | never | never |
| Goal cancelled | note | note | cancel, ground | cancel, hover** | cancel, hover | cancel, hover | note | refuse | note |
| Goal takes too long | never | never | fail, ground | fail, hover** | fail, hover | fail, hover**** | never | log | never |
| New `GoTo` or `Hold` | refuse | refuse | refuse | refuse | replace | replace | start | refuse | refuse |
| New `Takeoff` | refuse | start | refuse | refuse | refuse | refuse | refuse | refuse | refuse |
| New `Land` | refuse | done | replace, done | replace | replace | replace | start | refuse | refuse |
| Battery low | note | note | note | note | note | note | note | note | note |
| PX4 refuses the command | never | never | fail, ground | fail, ground | never | never | never | note | never |
| PX4 does not answer the command | never | never | fail, ground | open arm | never | never | never | note | never |
| PX4 is not landing 3 s after it was asked | never | never | never | never | never | never | never | SILENT | never |
| New mission asks to start | start | refuse | refuse | refuse | refuse | refuse | refuse | refuse | refuse |

| Word | Meaning |
|---|---|
| normal | The expected state. Nothing to do |
| note | Recorded and answered with the facts. Nothing changes |
| not ready | Reported as the reason the drone cannot be prepared. A `Takeoff` is refused. A waiting mission goes on |
| never | Cannot happen in this phase |
| refuse | Answered with a code and a reason. Nothing changes |
| start / replace | The new goal begins. With replace, the old one ends with `REPLACED` |
| done | The goal succeeds |
| cancel, ground / hover | The goal ends as cancelled. The drone stays on the ground, or brakes and hovers |
| replace, done | The `Takeoff` ends with `REPLACED` and the `Land` succeeds, because the drone never left the ground |
| fail, ground / hover | The goal fails with its own code. The mission goes on, so the tree can decide |
| shift | Everything stored moves by the amount of the jump. See below |
| end | The mission ends. The drone stays on the ground, disarmed |
| END, ground | The goal fails, output stops and the mission ends |
| LAND | The goal fails or is cancelled. Brake, land, end the mission |
| final | The landing goes on. The mission ends when it is down |
| SILENT | The goal fails, the mission ends and the adapter sends nothing more. The phase becomes *handed over*. PX4 or the pilot flies |
| LIMIT | Brake, then the rule in section 6 |
| log | Log an error and go on landing |
| open arm | See "An open arm command" in section 2 |
| release | The mission's ID is released and a new mission may start |

\* Counts only after PX4 has reported armed since this takeoff's arm command. Before that, "disarmed" is old news.
\*\* If the drone has not left the ground yet, it lands and disarms instead of hovering.
\*\*\* For the mission that has just ended, the answer is "accepted". For any other ID it is refused.
\*\*\*\* Only a `Hold` with a duration. One without has no limit.

### Landing without fighting a pilot

The adapter asks PX4 to land **once**, and only if a status less than 1 s old shows that it is still in control. Without such a status it does not ask. Either way it stops sending everything at that moment, heartbeat included, and only watches. The silence is also needed for the landing itself: while goals kept arriving, PX4 did not report the drone as landed and kept it armed, for the whole 30 s in three trials.

If the request was lost, PX4 lands about 1 s later by its Offboard-loss failsafe. Both ways end in PX4's Land mode, and both count as the landing the mission asked for. So the adapter never needs to repeat the command, and a repeated command can never take the drone back from a pilot.

### Position jumps

PX4 sometimes corrects its own estimate in one step and reports by how much. The drone did not move; the numbers did.

- The origins of `mission` and `takeoff`, the current target, the stopping point and the point to face move by that amount. **They never turn**, not even when the heading is corrected. TF carries the change, so a jump does not make positions stored in `mission` any worse. A drift from before the jump stays in them.
- After a heading correction, *keep* holds the direction the drone is really facing. *Angle*, *face a point* and *face the path* aim again with the better heading.
- **If a report was missed**, the counter has grown by more than one and the exact amount is unknown. The map can no longer be trusted, so the drone brakes, lands and ends the mission. This should be very rare, because PX4 sends 50 positions a second.
- **PX4 smooths goals internally and does not correct that part itself**, so shifting the goal alone still pulls the drone along by about a third of the jump. The adapter therefore makes PX4 start again from the new numbers:
    1. With the position message that reports the jump, and with each of the next two, it sends `TrajectorySetpoint`: position and velocity from that same message, the present heading, and "not used" (NaN) for the rest. It sends no goal in between. The heartbeat goes on.
    2. With the fourth message it sends whatever target is valid **then**: the shifted goal, a stopping point, or the place to hover. Never a target saved from before.
- **Only a drone that is flying and under our control gets this.** Before each message the adapter checks again that it is still in control, that the mission has not gone silent, and that position and velocity are valid. There is no timer, so nothing is left waiting to be sent after a pilot takes over, and nothing restarts a cancelled motion. PX4 can follow such a message in other modes too, so this matters.
- **While preparing, or touching the ground in a takeoff**, only the stored numbers move, and the table above still decides whether the takeoff goes on. Sending the measured velocity there could make PX4 start the takeoff by itself.
- **While PX4 is landing the drone, or after silence**, only the stored numbers move.
- **A second jump during this** starts it again from step 1. A braking limit that is already running is not extended.
- **If position messages stop in the middle of this**, the normal limits for lost data still count, on their own clock: silence after 0.5 s, and PX4 lands about 1 s later. Until then the drone goes on with its last command.
- **What is left, measured while hovering in simulation:** the drone moved at most 0.02 m along the jump, for 0.8 m sideways and for 0.4 m in height. A jump of 0.8 m together with a 10° heading correction turned it by about 1°, or up to 2° when the first message was left out. In the middle of a leg that also moved it about 0.25 m sideways. Reacting 0.1 s late cost up to 0.1 m.
- **In the other phases, also in simulation,** with jumps of 0.9 m and 1.5 m sideways: while holding, climbing or turning the drone moved at most 0.06 m sideways. While descending, only the jump of 0.9 m was flown, with the same result. A large jump during a climb took it up to 0.5 m higher while it braked. During braking a jump added up to 0.4 m to the stopping distance.
- **Known limit: while PX4 is landing the drone, it follows the jump.** PX4 keeps flying to its old numbers, and the adapter does not step in. From 2.1 m above the ground a jump of 0.9 m moved the drone 0.8 m, and 1.5 m moved it 1.3 m. The goal still ends with `OK`. At 0.6 m above the ground it hardly moved, but it tilted and touched down with more than the 0.3 m/s sideways that are allowed: up to 0.35 m/s and 8° after a jump of 0.9 m, up to 0.43 m/s and 16° after 1.5 m. A mission that needs an exact landing therefore corrects its descent by sight and sends `Land` only for the last part.

### Position from our own localization

PX4 keeps the **only** estimate of where the drone is. A localization program, on the companion computer or on its own hardware, has two ways to help, and neither needs a change here:

| What it knows | Where it goes | What the drone does |
|---|---|---|
| How the drone moves or where it is, many times a second: visual odometry, an extra flow or distance sensor | Into PX4 as a measurement, with its time and an honest uncertainty | PX4 combines it with its other sensors. The adapter does not notice where the position comes from |
| Where a known place is, now and then: a marker or a map | A frame of its own in TF, beside `mission`. Goals are converted before they are sent | Nothing jumps. The next goal is simply better |

- **Normal corrections are gradual** and are not position jumps.
- **Without GPS, PX4 jumps to a vision position** when that source starts, when it reports that it started again, and often after PX4 has rejected it for more than about 1 s. An optical flow sensor running at the same time does not prevent this. So such a source should start on the ground. With GPS in use, PX4 normally adjusts an offset instead and does not jump. Height and heading have their own rules. The adapter does not need to know any of this: it follows PX4's jump reports.
- **What does not fit:** a second program that sends `map` → `base_link`, a position sent to the adapter instead of PX4, or PX4's own estimate sent back to PX4 as if it were a measurement.
- **Which sources PX4 trusts**, and for what, is a PX4 setting in the vehicle file: `EKF2_OF_CTRL` for a flow sensor, `EKF2_EV_CTRL` for vision, and the sources for height and heading.
- **Whoever adds a source** provides the measurement time, frames, mounting offset, delay, uncertainty, quality and restart counter, and does not send the same sensor to PX4 twice as if it were two. They test losing, regaining and restarting each source, alone and together.
- **The jump sizes in section 7 are vehicle values**, so a vehicle whose localization corrects itself in larger steps can allow them.
- **Tried:** the jump measurements flew without GPS, on a position that our own script passed to PX4 over ROS, with corrections added on purpose. The position came from the simulator and was the only source, so this proves the path, not a localization method and not several sources together.

### How each event is recognised

| Event | Evidence |
|---|---|
| Takeover | While armed: PX4 leaves the mode the adapter asked for, reports a failsafe, or disarms for another reason than a landing or an unused arming. While disarmed: PX4 becomes armed and the adapter did not ask, or, during a mission, the selected mode changes to another one than Offboard or Land. One exception while the adapter is landing: PX4's Land mode is expected. PX4 or pilot is reported when PX4's data tells them apart, otherwise "unknown" |
| PX4 data lost | No new position, status or landed report within the times in section 7, or a clock that stops or runs backwards |
| Position, height or speed lost | PX4 marks any of them invalid in the position message, or the heading is not a number |
| Position jump | PX4's reset counters change |
| Battery | PX4's combined warning level, which covers all batteries. An unhealthy or empty battery counts as critical. Reported as `PX4_FAILSAFE` |
| Mission program dead | Its progress counter has not grown. It grows only after the tree completes a tick, so a frozen tree cannot look alive |

### What we cannot promise

- **Without a position PX4 cannot land at a point.** It descends, and drifts with the wind and its last speed.
- **When the adapter goes silent**, PX4 takes about 1 s to react. In the meantime the drone goes on with its last command. At 2 m/s without GPS it went about 3 m further, came back, and landed about 2 m from where the silence began (three trials).
- **If a pilot takes over in the same moment** as the adapter asks for Land, the land command can win. PX4 reports its state at most five times a second, so this window is usually a few tenths of a second. The report it relies on is at most 1 s old, and the command needs a moment to arrive. The pilot's next command wins, because the adapter never repeats its own.
- **If a pilot chooses a mode on the ground in the same moment** as the adapter selects Offboard, for its first step of a takeoff, the later one wins. If that is ours and no report came in between, nobody notices the pilot, and the drone takes off. The pilot's next switch works as always. The adapter never selects Offboard twice in one takeoff.
- **A radio that connects on the ground, for the first time or again after it dropped out,** counts as a choice: PX4 then takes the mode of its switch, even if nobody moved it. So switch it on before the mission starts.
- **After a pilot takes over, landing is up to the pilot.**
- **A mission that is ended just as the drone arms** may still let it rise briefly before it lands: about 0.4 m in tests of the logic alone. If the clock stops just after a climb command, about 1 m.
- **A ground station that arms in Offboard mode at the same moment as the adapter** looks like the adapter. PX4 does not say who sent a command.
- **A pilot who arms at the very moment a new mission clears an old arm command** can be switched off once, on the ground.
- **If somebody arms and disarms while no report reaches us,** we can miss it when PX4 gives the same reasons as the time before.
- **The heading is only as good as PX4's estimate.** In simulation that was already about 6° away from the true heading.
- **Everything measured is simulation.** The wind there pushes on the rotors only, not on the body. Position jumps were made with a simulated vision position and GPS off. Jumps while flying with GPS, corrections from a real camera, a jump of 1.5 m while descending, and a jump in a takeoff just after leaving the ground are not tested. The jump during a landing must be tested with GPS before the first real flight.
- **PX4 does not send its settings to ROS.** In simulation they are checked once at the start. On a real drone no program checks them yet.
- **The kill switch is not seen as a takeover at first.** PX4 stops the motors but stays armed and in Offboard for 5 s, and no message we receive says so. The adapter goes on sending. If the pilot releases the switch in that time, the drone flies on. So it [stays on until the drone is reported disarmed](first-real-flight.md#the-pilots-checklist).
- **A wrong height in PX4 is not noticed.** The adapter has no second source. In one simulated flight PX4's vertical speed was wrong by up to 1 m/s for 12 s: it reported a climb while the drone sank 3 m, and stood on a pad in the middle of a `GoTo`. Near a target, [`KeepAboveTarget`](target-map.md#approach-a-target) compares with the camera.

## 5. PX4 settings this depends on

| Setting | Value | Why |
|---|---|---|
| `COM_OBL_RC_ACT` | 4, Land | The adapter's silence must end in a landing. PX4's default changes to Position mode and follows the sticks: a throttle stick left at the bottom then means "descend" |
| `COM_OF_LOSS_T` | 1 s | How soon that happens |
| `COM_LOW_BAT_ACT` | 2, Land | At critical level PX4 lands. PX4's simulator default is 3, which returns home and needs a global position. On a real drone the default is 0, which only warns |
| `COM_FAIL_ACT_T` | 0 s, in simulation only | PX4's default waits 5 s in Hold before it lands, even if it was already landing. Measured with Hold available: 12 s until disarmed instead of 7 s. A real drone keeps PX4's value, because [the pilot needs it](first-real-flight.md#the-pilots-checklist) |
| `COM_DISARM_LAND` | 2 s | Disarms after a landing |
| `COM_DISARM_PRFLT` | 10 s | Disarms if the drone is armed but never leaves the ground |
| `COM_ARM_WO_GPS` | 1, in simulation only | Arming without GPS. It is PX4's default too, but a pilot may have chosen to forbid it |
| `NAV_RCL_ACT` | 3, Land | Losing the radio lands. PX4's default flies home. More than 10 m away it first climbs to 30 m, whatever our height limit is. Without a radio at arming, as in simulation, PX4 ignores this |
| `COM_RCL_EXCEPT` | 0 | No mode ignores a lost radio, Offboard included |
| `NAV_DLL_ACT` | 3, Land, if the vehicle names a ground station. Otherwise 0 | Any other value also stops the drone from arming without a ground station |
| `UXRCE_DDS_SYNCT` | 0 | PX4 stamps its messages with its own clock, the time since it started. All limits count in that clock, see "Time" in section 7. PX4's default, 1, mixes in the wall clock of our computer. With it, the node never becomes ready and names this setting |

In simulation, startup [applies and checks them](px4-settings.md).

## 6. Waiting limits

Two limits, both adjustable per vehicle, and both can be turned off. Turning off the first also turns off `Hold` without a time limit. The second counts only when there is **no goal**. A `Hold` is a goal, so a mission can hover on purpose for as long as it wants:

| Limit | Default | Warning |
|---|---|---|
| The mission program is dead or frozen, in any phase of a mission | 5 s | – |
| The drone hovers with no goal, while the mission program is alive | 30 s, from when the last goal ended | At 20 s |

Reaching a limit is always recorded as a mission error and fails automated tests, also when the mission recovers.

**What the drone does then** depends on who could take over. Each vehicle names its supervisor: `nobody`, `radio` or `ground_station`.

- **`nobody`** (always in simulation): brake, land, end the mission.
- **A named supervisor that is connected**, with that link's loss, critical battery and Offboard loss all set to Land: keep hovering and raise an alarm. It ends when somebody takes over, asks for "land now", or the mission sends a new goal. If the link is lost or the battery gets low, the drone lands.
- **A named supervisor that is not connected**, or settings that are not confirmed: land.

**Only `nobody` is built.** A vehicle that names another supervisor is refused at startup with a clear message, so nobody relies on something that is not there.

## 7. Numbers

Starting values. "Measure" means that measurement must still confirm or replace it.

| Quantity | Value | Basis |
|---|---|---|
| Default speed | 2 m/s sideways, 1 m/s up and down, 45°/s turning | Chosen. 2 m/s peaked at 2.1 m/s in trials |
| Vehicle maximum, x500 | 5 m/s sideways, 2 m/s up, 1.5 m/s down, 60°/s turning | Measure. The turning speed is PX4's default |
| Allowed space, default | 50 m around the start, 0.3 m to 20 m above it; if either end is below 1 m, target within 1 m sideways at acceptance. To end below 1 m, sideways speed at most 0.5 m/s, no braking and any running `GoTo` target within 1 m sideways | Chosen. Near 0.3 m, a mission that needs a tight height passes a smaller tolerance; a small height jump still shifts the stored goal as usual |
| Test leg, 12 m at 2 m/s | Peak at most 2.4 m/s, tilt at most 20° | Trials: 2.1 m/s, 13° |
| Arrival | Within 0.4 m and slow, for 1 s. At the moment of arrival the true speed is below 0.3 m/s | Trials. Slow is what PX4 estimates. In that second the true speed was up to 0.4 m/s |
| Loosest arrival tolerance that a goal may ask for, per vehicle | 1 m | Chosen. A looser one is refused, like a speed that is too high |
| Distance from the line, level leg | At most 0.4 m | Trials: 0.20 m at 2 m/s, 0.23 m at 3 m/s |
| Distance from the line, sloped leg: one that climbs or descends on its way | At most 0.5 m | Trials at the default speeds: 0.31 m up and 0.17 m down with 5 m of height over 12 m, 0.23 m with 5 m over 40 m, 0.15 m with 8 m over 4 m. At 3.2 m/s 0.37 m. **Not always met when a goal replaces another one in flight:** the drone does not stop, so it begins with a curve. 0.70 m when it was still climbing and had to descend |
| Requested heading | Within 6° of PX4's own estimate | Measure |
| Cancel at 3 m/s | Stops within 5 m and stays in the air. At steady speed, PX4's estimated speed never rises more than 0.2 m/s above what it was. While still speeding up it first rises a little more, about 0.3 m/s at 3 m/s and more at higher speeds | Measured: 3.5 m. From just under 5 m/s: 6.9 m |
| Braking limit | 10 s | Measure |
| Position too old | 0.5 s | Chosen: 1 m of flight at default speed. PX4 sends 50 a second |
| Status too old | 2.5 s in general, 1 s to ask for Land | PX4 sends at least two a second |
| Landed report too old | 3.5 s | PX4 sends at least one a second |
| Small position jump, per vehicle | Up to 1 m sideways and 0.3 m in height | Measure |
| Touchdown | At most 1 m/s down, 0.3 m/s sideways | Measure |
| PX4 answers the arm command | 5 s | Chosen |
| PX4 is in Land mode after being asked | 3 s | PX4's failsafe needs about 1 s |
| Clock has stopped | 10 s on the computer's own clock. If PX4 goes on without it, its messages come from the future and cannot be used. After 0.5 s of such positions the adapter is silent. After one such status or landed report, only a new one can say that the drone is safe | Chosen |

The defaults and limits of the drone are in the [vehicle file](vehicles.md#numbers-for-flying). What the flight report judges is fixed in its code.

**Time.** All limits use the flight clock, and that is PX4's own: a time stamp of PX4 counts as it is. What this clock shows now is the simulator's clock in simulation. On a real drone it is worked out from the computer's steady clock and the message that arrived with the smallest delay. So data that is delayed later looks as old as it is. A delay that has been there since the start stays invisible, and so does up to 0.24 s that builds up slowly over a flight of 20 minutes. The [flight node](flight-node.md#time) says why. A slow simulator changes nothing. Only the last row uses real time, and so do the 5 s of silence after a start of the adapter, because "now" can still move forward then, and the 0.03 s around a command, because the way to PX4 takes real time.

## 8. Messages

The definitions are in the package [`flight_interfaces`](../src/flight_interfaces). Names are relative, so a vehicle prefix can be added later.

| Name | Type | Purpose |
|---|---|---|
| `flight/takeoff`, `flight/go_to`, `flight/hold`, `flight/land` | actions | The goals in section 3 |
| `flight/begin_mission` | service | Starts a mission with a new ID and optional stricter limits. Fixes the start point. An ID that this adapter has seen since it started is refused |
| `flight/end_mission` | service | Ends it, finished or cancelled. Answers at once. In the air it lands. Safe to repeat |
| `flight/land_now` | service | Needs no ID. Anyone may call it. It always applies to the mission running now |
| `flight/mission_progress` | topic | The mission program's sign of life, and which goals are cancelled |
| `flight/state` | topic | Who is in control, the phase, what is valid, and why not |
| `flight/odometry` | topic | Pose in `map`, speed in `base_link`, both with PX4's own error estimate and the time PX4 measured them |
| `flight/goal` | topic | Where the running `Takeoff` or `GoTo` leads, in `mission`. Only for display |
| TF | | `map` → `base_link`, `body_level`, `mission`, `takeoff`, all sent together with each odometry message |

`map` is PX4's own local frame and can jump. Because TF sends the origins with every position, a lookup at the time of an image is right before and after a jump. Only in the one step where the jump happens is it not. `VehicleState.estimate_epoch` grows by one with each jump, and `last_jump` says when. Detections from within 0.1 s of a jump should be dropped, and a program can notice that stored positions became less certain.

**Codes** say what happened, not what the drone does about it. The phase says that.

The mission program publishes `MissionState` and `BTTransition`.

## 9. Left for later

`Track` (following a moving target), hovering under a supervisor, and named anchors. Room is kept: a new action, two more supervisor values, an alarm field, and more frame names. None changes the definitions here.
