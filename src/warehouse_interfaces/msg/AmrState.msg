# The floor robot (the rover): where it is, what it does, what is on its deck.
uint8 IDLE=0
uint8 MOVING=1
uint8 WAITING=2      # at the bay's entrance, the stacker's forks are in the bay
uint8 DOCKED=3
uint8 FAULT=4

std_msgs/Header header
float64 x            # warehouse frame (m)
float64 y
float64 yaw          # rad
float64 v            # m/s (negative: backing out of the bay)
float64 w            # rad/s
uint8 mode
string station       # the station it is at, or heading to while MOVING
bool box_present
string item_id
string message
