# One warehouse order: a box in (receiving -> rack) or out (rack -> dispatch).
uint8 INBOUND=0
uint8 OUTBOUND=1

uint32 id
uint8 type
string item_id
string state         # queued, running, done, failed, canceled
string step          # what it waits for now (e.g. "rover to receiving")
int16 column         # its cell (-1: none yet)
int16 level
string message
float64 created      # seconds (unix time)
float64 finished
