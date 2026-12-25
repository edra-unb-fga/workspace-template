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
