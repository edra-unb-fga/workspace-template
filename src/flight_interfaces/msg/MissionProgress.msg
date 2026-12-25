# Sent by the mission program after each completed tick of the tree, at least twice a second.
# Never sent from a separate timer: a frozen tree must look frozen.
std_msgs/Header header
string mission_id
uint32 completed_ticks
uint32 cancelled_through        # goals up to this number are cancelled, also one still on its way. 0 = none
