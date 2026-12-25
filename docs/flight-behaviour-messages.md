# Flight message definitions

> **Agreed, not in use yet.** The package `flight_interfaces_next` has them, and a test compares it with this page. They belong to the [flight behaviour](flight-behaviour.md) contract and replace today's `flight_interfaces` at the switch-over in issue #92. From then on the package is the source, and this page and the test go away.

## Actions

### `Takeoff.action`

```text
string mission_id
uint32 sequence
float32 height                  # m above the ground here, at least 1
float32 max_climb_speed         # m/s, 0 = default
float32 timeout                 # s, 0 = calculated from the height
---
uint16 code                     # FlightCode
string message
---
float32 height                  # m above the ground at this takeoff
```

### `GoTo.action`

```text
string mission_id
uint32 sequence
geometry_msgs/PointStamped target   # header.frame_id is required: mission, takeoff or body_level (needs a recent stamp)

uint8 HEADING_KEEP=0
uint8 HEADING_ANGLE=1
uint8 HEADING_FACE_POINT=2
uint8 HEADING_FACE_PATH=3
uint8 heading_mode
float32 heading                     # rad, anticlockwise from x of the target's frame (HEADING_ANGLE)
geometry_msgs/PointStamped face_point   # HEADING_FACE_POINT

float32 max_horizontal_speed        # m/s, 0 = default
float32 max_vertical_speed          # m/s, 0 = default. Checked against the climb or descent limit
float32 max_yaw_rate                # rad/s, 0 = default
float32 tolerance                   # m, 0 = default
float32 settle_time                 # s, 0 = default
float32 timeout                     # s, 0 = calculated from distance and speed
---
uint16 code                         # FlightCode
string message
geometry_msgs/PoseStamped final_pose    # in the mission frame
---
float32 distance_remaining          # m
float32 speed                       # m/s
```

### `Hold.action`

```text
string mission_id
uint32 sequence
float32 duration                # s, more than 0. Counts from when the drone is slow, or from the braking limit
bool until_replaced             # true: no time limit, duration must be 0. Set exactly one of the two
---
uint16 code                     # FlightCode
string message
---
float32 remaining               # s, -1 with until_replaced
float32 speed                   # m/s
```

### `Land.action`

```text
# Cannot be cancelled by the mission. Succeeds when landed and disarmed.
string mission_id
uint32 sequence
---
uint16 code                     # FlightCode
string message
---
float32 height                  # m above the start point
float32 descent_speed           # m/s
```

## Services

### `BeginMission.srv`

```text
string mission_id               # new and unique
flight_interfaces/FlightLimits limits
---
bool accepted
uint16 code                     # FlightCode
string message
flight_interfaces/FlightLimits limits   # the ones in force
```

### `EndMission.srv`

```text
# Answers at once. Watch VehicleState for the landing. Safe to repeat.
string mission_id
bool completed                  # false: cancelled or failed
string reason
---
bool accepted
bool on_ground                  # false: the drone is now braking to land, or is handed over
uint16 code                     # FlightCode
string message
```

### `LandNow.srv`

```text
# Ends the mission and lands. Needs no mission ID: it applies to the mission running now. Never overrides a pilot or PX4.
string reason
---
bool accepted
uint16 code                     # FlightCode
string message
```

## Messages

### `VehicleState.msg`

```text
# What the drone is doing, who controls it, and what is known.
# Published on every change and at least 5 times a second.
# header.stamp: when PX4 measured the newest position in here, the same as in flight/odometry. 0 without a position.
# It is not the time of publication, and stays the same while no new position comes.
std_msgs/Header header
string mission_id               # empty when there is no mission
string last_mission_id          # the last one released
uint16 last_mission_code        # FlightCode: how it ended

uint8 PHASE_IDLE=0
uint8 PHASE_WAITING=1
uint8 PHASE_PREPARING=2
uint8 PHASE_TAKING_OFF=3
uint8 PHASE_MOVING=4
uint8 PHASE_HOLDING=5
uint8 PHASE_HOVERING=6           # no goal: braking or standing
uint8 PHASE_LANDING=7
uint8 PHASE_HANDED_OVER=8
uint8 phase
bool mission_ending             # this landing is the last one

uint8 GROUND_UNKNOWN=0          # in the air, or not known to be down
uint8 GROUND_SAFE=1             # landed and disarmed
uint8 GROUND_CAN_BE_PREPARED=2
uint8 GROUND_READY_TO_ARM=3
uint8 ground
string not_ready_reason         # why it cannot be prepared or, while preparing, why PX4 will not arm

uint8 CONTROL_NOBODY=0          # disarmed
uint8 CONTROL_ADAPTER=1
uint8 CONTROL_PILOT=2
uint8 CONTROL_PX4=3
uint8 CONTROL_UNKNOWN=4         # not this adapter, or no data from PX4
uint8 control

bool px4_connected
bool armed
bool position_valid
bool heading_valid
bool dead_reckoning             # position is being guessed from movement alone
uint32 estimate_epoch           # grows by one with every position or heading jump
builtin_interfaces/Time last_jump   # when PX4 measured the newest one

uint8 BATTERY_UNKNOWN=0
uint8 BATTERY_OK=1
uint8 BATTERY_LOW=2
uint8 BATTERY_CRITICAL=3
uint8 battery
float32 battery_remaining       # 0 to 1, NaN when unknown

uint32 last_sequence            # highest goal number seen, also refused ones
string detail
```

### `MissionProgress.msg`

```text
# Sent by the mission program after each completed tick of the tree, at least twice a second.
# Never sent from a separate timer: a frozen tree must look frozen.
std_msgs/Header header
string mission_id
uint32 completed_ticks
uint32 cancelled_through        # goals up to this number are cancelled, also one still on its way. 0 = none
```

### `FlightLimits.msg`

```text
# Limits for one mission. They may only be stricter than the vehicle's.
# A speed or radius of 0 means "use the vehicle's".
float32 max_horizontal_speed    # m/s
float32 max_climb_speed         # m/s
float32 max_descent_speed       # m/s
float32 max_yaw_rate            # rad/s
float32 max_radius              # m from the start point
bool set_heights                # false: use the vehicle's two heights
float32 min_height              # m above the start point
float32 max_height              # m above the start point
```

### `FlightCode.msg`

```text
# Why a request was refused or a goal ended. Constants only.
# A code says what happened. VehicleState.phase says what the drone is doing now.
uint16 OK=0

# 100-199: the request was refused. The current motion goes on.
uint16 INVALID_REQUEST=100      # not a number, missing field, wrong range
uint16 WRONG_MISSION=101        # not the current mission, or an ID used before
uint16 OUT_OF_ORDER=102         # sequence number is not newer
uint16 WRONG_PHASE=103          # for example GoTo on the ground
uint16 UNKNOWN_FRAME=104        # no frame, unknown frame, or body_level without a recent stamp
uint16 OUTSIDE_LIMITS=105       # space or speed
uint16 NOT_READY=106            # the drone cannot be prepared; text says why
uint16 NOT_IN_CONTROL=107       # a pilot or PX4 is flying

# 200-299: the goal ended. The mission goes on.
uint16 CANCELLED=200
uint16 REPLACED=201
uint16 TIMEOUT=202
uint16 POSITION_JUMP=203
uint16 PREPARATION_FAILED=204   # PX4 checks, mode or arming refused
uint16 DID_NOT_TAKE_OFF=205

# 300-399: the mission is over. It cannot take off again.
uint16 PILOT_TOOK_OVER=300
uint16 PX4_FAILSAFE=301
uint16 TAKEN_OVER=302           # by somebody, PX4 does not say who
uint16 PX4_DATA_LOST=303        # also when the clock stops
uint16 POSITION_LOST=304
uint16 LANDED_UNEXPECTEDLY=305
uint16 LAND_NOW=306
uint16 MISSION_ENDED=307
uint16 MISSION_PROGRAM_DEAD=308
uint16 HOVERED_TOO_LONG=309
uint16 ARM_NOT_ANSWERED=310
uint16 LAND_NOT_CONFIRMED=311
uint16 MAP_LOST=312             # a position jump was missed
```
