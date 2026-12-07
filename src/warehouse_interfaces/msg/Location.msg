# A place a box can be: a cell of the rack, or the I/O station (the rover's
# deck, docked in the I/O bay at the front end of the aisle).
uint8 CELL=0
uint8 IO=1

uint8 kind
uint8 column   # cells: 0-based from the I/O end of the rack
uint8 level    # cells: 0-based, 0 = bottom
