# One entry of the target map. docs/target-map.md explains the rules.

uint32 id
uint32[] earlier_ids            # other identities that this target had. They stay valid
string class_id                 # as the detector names it, such as DICT_4X4_50:7

geometry_msgs/Point place       # the top of the target, in the frame mission, in metres
float32 sideways_m              # 95 % of errors are below this, sideways
float32 height_m                # ... and in height
builtin_interfaces/Time last_seen   # time of the newest image that showed it
float32 camera_above_m          # how far above it the camera was, at camera_above_time. PX4's height is not in it. 0: not known
builtin_interfaces/Time camera_above_time   # of the newest image with a sighting of it, also one that the map did not believe

uint8 MARK_NONE=0
uint8 MARK_VISITED=1            # for good
uint8 MARK_SKIPPED=2            # can be taken back with MARK_NONE
uint8 mark
bool verified                   # false: visited, but the position jumped during the landing

# Whether a landing may begin, and if not why. A yes is no ticket: it holds only until may_land_until, and only
# while the drone's numbers have not changed. The mission node TargetPlace checks both.
uint8 CODE_OK=0
uint8 CODE_NOT_USABLE=1
uint8 CODE_VISITED=2
uint8 CODE_NOT_FLYING=3
uint8 CODE_MAY_BE_VISITED=4
uint8 CODE_NOT_WATCHED=5
uint8 CODE_OUT_OF_RANGE=6
uint8 CODE_NOT_SURE=7
uint8 code
string reason                   # empty if a landing may begin
bool may_land
builtin_interfaces/Time may_land_until

# Identifies a watch begun in range. CODE_NOT_WATCHED with a number means wait, never descend.
# Only CODE_OK or CODE_OUT_OF_RANGE below near_m may continue the same watch before expiry.
uint64 landing_watch

bool has_heading                # step 1 knows no headings
float32 heading                 # radians in mission, NaN without one
