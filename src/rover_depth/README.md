# rover_depth

The rover's RealSense depth camera, read for driving. One node,
`depth_terrain`, started by `rover_bringup` whenever the camera is enabled.
Besides it: `front_stop_gate` (owns the collision monitor's FrontStop zone)
and `motion_guard`, the last check before the motors (below).

## What it does with every depth frame

1. **Measures the camera's real pose from the floor.** A mount tilted by
   1° puts the floor 3.5 cm off at 2 m, which is why the costmaps used to
   ignore everything below 6 cm. RANSAC picks the floor among the points
   near it (a board on the floor is not the floor), then Gauss–Newton on the
   rotation group refines roll, pitch and height: `R ← exp(ω^) R`, a step
   `ω` in the Lie algebra so(3), rotating about the camera's own centre. The
   running estimate is an average in the algebra, and a frame whose floor
   disagrees with it by more than 3.4° or 3 cm (`FrameGate`: a ramp, a board
   taken for the floor) is not trusted for that frame. Result: the floor is
   flat to about a centimetre, and the robot's own pitching when braking or
   rolling over a cable cover is followed frame by frame.
2. **Reads the terrain pixel by pixel**, in the robot's frame:
   - floor, a threshold it rolls over (up to `max_step`), an obstacle (up to
     its height), something above its height (it passes under, e.g. a table
     top);
   - **drops**: a pixel's ray that should meet the floor nearby but goes
     further (it sees a lower floor) or brings nothing back where a near
     floor would have answered. From 20 cm up the treads of stairs going
     down are hidden behind their nosings, so "no floor where floor should
     be" is how they show. The point where the ray crosses the floor's level
     is reported as an obstacle, 10 cm up, so the robot stays short of it;
   - **stairs up** (risers one behind the other, each starting where the last
     ended) and **stairs down** (levels below the floor, when in sight);
   - **the narrowest opening ahead** against the robot's width, only where the
     camera sees wide enough to judge.
3. **Publishes**

   | topic | |
   | --- | --- |
   | TF `base_footprint → camera_terrain` | the camera as measured, every frame |
   | `/depth/obstacles` | obstacles and drop marks (PointCloud2, `camera_terrain`) |
   | `/depth/floor` | the floor, for clearing (PointCloud2, `camera_terrain`) |
   | `/depth/terrain` | JSON, 2 Hz: calibration, nearest drop, threshold, obstacle, stairs, opening, overhead |

## Out of sight, not out of mind

A D435 sees nothing nearer than about 30 cm. On 2026-12-09 a 25 cm box,
under the lidar's plane, was seen and held the robot; as the robot crept up
to it the box left the image, the collision monitor (no memory of its own)
let it go on, and it touched the box. Now obstacles stay in
`/depth/obstacles` while out of sight (`ObstacleMemory`, in the odometry
frame, within 1.5 m, up to a minute), until the camera sees their place
again: then what it sees there wins. A remembered point inside the robot's
outline is dropped (it would only lock the robot), and so is anything lower
than 4 cm (`memory_min_height`). `/depth/terrain` reports `memory: {points, dist}`.

In the Gazebo hall (`rover_gazebo`, same day) the rover rolled over a 1.5 cm
cable cover: the body pitched 2.1°, more than the 1.7° a frame's floor was
then allowed to differ by, so the stale estimate was kept; the flat floor
ahead came out 2-3 cm high, an obstacle, and the memory kept it where the
camera could not look again. The rover stood still for good. Since then a
frame may differ by up to 3.4° and 3 cm, and nothing under 4 cm is
remembered (tests `FrameFloor.ACableCoverUnderTheWheelsIsNotAnObstacleAhead`,
`ObstacleMemory.LowPointsAreNotRemembered`).

## On a glossy floor (measured in the hangar, 2026-12-09)

The hangar's epoxy floor is a mirror beyond about a metre: the camera sees
the floor itself near the robot and, further out, the mirror images of the
benches and walls, below the floor - exactly where a drop's lower floor
would be. What keeps those from being drops:

- **the mirror check**: a reflection is an isometry of determinant −1; for
  a point below the floor, its mirror image above the floor is projected
  into the image, and if the camera sees a surface there at the same
  disparity (±0.5 px: a stereo camera's error is constant in disparity, not
  depth), the point is a reflection. Missing returns and unconfirmed points
  within 6 px of a reflection belong to the same mirror image;
- **the stereo band**: the D435's left band (fx·B/depth pixels, plus a
  10 px ragged edge) never answers;
- **density** (missing returns count in dense patches only) and **a vote**
  (a drop must stay at the same place of the odometry frame in 2 of 3
  frames: glints and passing reflections flicker, an edge holds still);
- missing returns trusted within 0.8 m of the camera only (about 0.7 m in
  front of the robot: enough to stop from 0.5 m/s, not from 5 km/h).

On the robot, standing: the floor calibrated to 0.2 cm rms (camera −0.4°
roll, 0.0° pitch, +2 mm against the URDF); ~7000 reflection points a frame
rejected; reports with a (false) drop down from every one to about 1 in
11, mostly while people walked past (their dark clothes return no depth, so
their reflections are not confirmed). Hence the separate switch
`terrain.drops`: the obstacle part (heights, thresholds, openings) can drive
the robot while drops are only reported, until downward distance sensors are
fitted. 15 frames/s at ~17% of one core.

## Switching it on for driving

It always reports. It drives decisions only when the robot profile says
`terrain.enabled: true` (panel: Robot → Ərazi): then the costmaps and the
collision monitor take `/depth/obstacles` and `/depth/floor` instead of the
raw camera cloud; with `terrain.drops: false` drop marks stay out of
`/depth/obstacles` (reported only). Set the robot's height (load included) and the highest
threshold it rolls over there too. Check `/depth/terrain` on the robot's own
floors first:

    ros2 topic echo /depth/terrain

Dark or very shiny floors can return no depth; `no_return_range` (0.8 m)
keeps "no return" counted as a drop only that near.

## Limits

The D435 sees neither glass nor mirrors reliably, nothing nearer than about
30 cm, and only ahead: reversing and turning on the spot are blind to drops
behind. Downward distance sensors at the corners would close that.

## motion_guard: the last check before the motors

Between `cmd_vel` and motor_bridge (`cmd_vel_guarded`), in every mode: with
Nav2 down nothing else checks the web joystick. For each command it
simulates the robot's outline until standstill (0.35 s reaction, then
braking at 1 m/s² and 2 rad/s²) against the lidar's and the camera's points,
and holds the command back if the outline would come nearer than 5 cm to
anything *and* nearer than it is now. So only the way towards an obstacle is
held: backing away and turning away always pass; a turn the corners have
room for passes on its own when forward is held ("turn_only"). Points more
than 6 cm inside the outline are the robot itself and do not count.

- Lidar silent for 0.5 s: nothing moves. Camera silent (when started): no
  forward driving, since only it sees low things ahead; backing and turning
  stay possible.
- `/safety/operator_stop` (the panel's STOP, latched): nothing moves until the
  panel's "Davam et" releases it. Releasing it never lifts the obstacle checks.
- Direction watch: once the robot has moved 8 cm by its wheels, the scan
  before and after must fit that move better than the same move turned round.
  Twice the other way: the drive's forward/backward setting is wrong
  (motor_bridge `reverse_drive`), and everything is held until it is changed
  or the operator presses STOP and "Davam et". With the wheels' axle at one
  end of the platform (`axle_shift`: how far away the other end's is) a turn
  on the spot tells as well, before the robot has gone anywhere: the scans
  turn about the other end. The panel then offers the right profile with one
  press ("Düzəlt"): the platform turned round under the sensors, only the
  motors, or only the axle (rover_web `readiness.mount_problem`,
  rover_bringup `profile.remounted`).
- Touching: Nav2's approach zone (FootprintApproach) holds *every* motion once
  points are inside the outline, backing away too. While anything is within
  1 cm of the outline the guard switches that zone off and does the job
  itself; back on once 4 cm clear.
- `/safety/guard` (JSON, latched, on change and every second): per direction
  (forward, backward, left, right) what holds it back (`lidar`, `camera`,
  `lidar+camera`, `camera_missing`, `hold`, `direction`, `lidar_missing`),
  the direction watch's two findings (`direction`, `axle`: `unknown`, `ok`,
  `reversed`),
  the nearest point and its sensor, the last refused command. The web
  panel's Manual tab shows it (the drive buttons turn red).

Forward is the camera's side, always: the obstacle checks work in the robot's
own frame, and so do the panel's drive buttons and Nav2. Which end of the
drive that is comes from the robot profile: positions are entered in the
drive's frame and the camera's yaw says where it looks; with the camera on
the drive's back, every position is turned round and motor_bridge flips
linear motion (`reverse_drive`). Away from the camera only the lidar sees.
The direction watch tells when the profile has it otherwise than the robot is
built, e.g. after the platform was turned round.

## Tests

    colcon test --packages-select rover_depth

Depth images rendered by ray casting a scene of boxes through a D435-like
pinhole camera (`test/scene.hpp`): the Lie group maps; the calibration
(3° pitch, 1.5° roll, 1 cm height found to 0.1° and 2 mm; a board on the
floor ignored); drops, stairs down from a low camera, wide steps down, stairs
up, a 1.8 cm threshold against an 8 cm step, a table the robot passes under
or not by its height, doorways 84 and 70 cm against a 79 cm need, noise; and
the node end to end (16-bit image, camera info, TF in; calibration, the edge,
the cloud's frame out). motion_guard: the stopping path against walls ahead,
behind, at the corners and pressed against the nose, the robot's own parts,
which sensor saw it, the turn-only fallback, blind forward driving; the
direction watch on noisy scans (told the right way, the wrong way, the axle at
the other end, all of them in curves, scans late in a turn, one mismatch only, wheels spinning in the air, a featureless corridor); and the
node end to end (a wall 10 cm ahead, the operator's STOP and its release,
a silent lidar, something touching the nose with a stand-in collision
monitor).
