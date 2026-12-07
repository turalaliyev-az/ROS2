uint8 column
uint8 level
bool occupied    # the occupancy matrix: 1 = a box, 0 = free
string item_id   # the box's id (e.g. KLT-0042); empty when the cell is free
float64 x        # where a box in this cell sits (its centre on the shelf), warehouse frame
float64 y
float64 z        # the shelf surface the box rests on
