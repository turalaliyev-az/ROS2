# The stacker (storage and retrieval machine) in the aisle in front of the rack.
uint8 IDLE=0
uint8 MOVING=1
uint8 PICKING=2
uint8 PLACING=3
uint8 FAULT=4

std_msgs/Header header
float64 x          # travel along the rail, warehouse frame x (m)
float64 z          # height of the top of the forks (m)
float64 fork       # fork extension (m): + into the rack, - into the I/O bay
float64 vx         # travel speed (m/s)
float64 vz         # lift speed (m/s)
bool carrying
string item_id     # the box on the forks
uint8 mode
string fault       # why it stopped (mode FAULT)
