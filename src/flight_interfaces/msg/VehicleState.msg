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
uint16 mission_ending_code      # FlightCode for the current mission, 0 while it is not ending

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
