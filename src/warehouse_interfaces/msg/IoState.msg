# The I/O station: the bay at the aisle's front end where the rover docks and
# the stacker's forks reach its deck.
std_msgs/Header header
bool rover_docked   # in the bay and standing still: the forks may reach in
bool box_present    # a box on the rover's deck
string item_id
bool fork_in_bay    # the stacker's forks are in the bay: the rover must not move
