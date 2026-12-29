# rover_tracks

Ways taught by driving them once. The operator drives the robot along a way,
its places on the map are kept as a line, and the robot drives that line again
by itself, between virtual borders on its left and right.

- **Recording.** A point every 20 cm, in navigation mode on a finished map.
  Backing up along the line takes its last points away again. A place that
  jumps (the robot found itself elsewhere on the map) ends the recording; what
  it has can still be saved.
- **Borders.** 0.6 to 5 m from the line, each side on its own, 1.2 m unless
  changed. [CorridorLayer](src/corridor_layer.hpp) makes everything beyond them
  an obstacle in the planner's map. Between them the robot keeps to the line
  (simulation: 8-11 cm off it on average, up to 30 cm in corners) and leaves
  it only to go round something. If there is no
  room for that it waits, tries three times and then asks.
- **Driving.** `tracks_node` only decides; the web panel (`rover_web`) starts
  it and drives each piece as an ordinary goal, with the same checks and the same
  STOP. No piece is driven before the planner's map shows the borders. A way
  that comes back to itself (out and back, a round) is cut where it turns, or
  the planner would leave the loop out; there the robot stands 2-3 s.
- STOP, the joystick, another goal, a dead sensor, a restart, or the robot more
  than 15 cm over a border end the drive. Only "Davam et" goes on, from there.
- Kept in `~/.rover/tracks.json` per map, written so that a power cut leaves the
  old or the new file, and with a copy.

What the borders are not: the controller, backing up from an obstacle and the
turn on the spot do not know them, so the robot can be some centimetres over
one for a moment. A drop or a road beside the way needs a real barrier, or
borders well inside it. And they are only as true as the robot's place on the
map: a taught way needs the lidar to recognise its surroundings.

## Points put down by driving

The operator drives the robot about; wherever it is left standing for 3 s a
point is put down by itself, until "Bitdi" (Manual tab, "Nöqtə yığmağa
başla"). Then the robot is sent to one of them, or to all in order, there or
back: ordinary goals, with the panel's checks and STOP.

- Left standing means by the wheels' odometry, and with nothing telling the
  robot to drive: held back by an obstacle with the button still pressed, no
  point. A stop within 30 cm of the last point corrects that point; near an
  older one nothing is put down. "İndi qoy" does not wait.
- **On a finished map** they are kept per map in `~/.rover/points.json`.
- **Where there is no map** ("Xəritəsi olmayan yerdə başla") SLAM draws one from
  where the robot stands, in mapping mode. When it corrects its map (back at a
  place seen before), each point moves with the graph's nodes within 1.5 m of
  it. These points last as long as that mode; saved, the map takes them along.
- Any drive the robot is sent on by itself ends the putting down.

[point_book.hpp](include/rover_tracks/point_book.hpp) decides, `tracks_node`
gives it the robot's place. Topics: `points/command`, `points/state`.

Topics of the ways: `tracks/command`, `tracks/state`, `tracks/event`, `tracks/corridor`, JSON,
described at the top of [tracks_node.cpp](src/tracks_node.cpp).
