# The topic `targets`: on every change, and at least five times a second.

std_msgs/Header header          # frame mission. stamp: when this list was made
string mission_id               # empty before the first mission
uint32 estimate_epoch           # of flight/state: the drone's numbers that the places belong to
uint32 revision                 # grows with each mark
bool usable
string reason                   # why it is not usable. Empty if it is
target_interfaces/Target[] targets  # the confirmed ones, nearest to the drone first
