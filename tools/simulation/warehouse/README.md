# Warehouse simulation with the real rover software

The warehouse (rack, stacker, I/O bay, warehouse manager) with the rover's
real software as its floor robot: its web server in navigation mode starts
the same Nav2, AMCL and collision monitor as on the robot, on the warehouse
map. Only the hardware is simulated. Everything runs in ROS domain 61,
localhost only, with its own robot data folder, so the real robot is never
touched.

| part | what runs |
| --- | --- |
| rover hardware | `demo/sim.launch.py` (nav2_loopback_sim moves the robot, robot_state_publisher, the people detector) with `SIM_WORLD` = the warehouse map and its own lidar off (`SIM_SCAN_TOPIC`); `warehouse_sim floor_lidar_sim`: the lidar, rays cast against the warehouse's exact geometry (~0.8 deg, ±1 cm), plus `/sim/ground_truth` |
| rover software | `rover_web_server`, panel http://localhost:8190 (key `warehouse-sim-8190`) |
| warehouse | `rover_warehouse warehouse_rover.launch.xml`: stacker_sim, warehouse_manager (panel http://localhost:8100), bay_detector, bay docking server, rover_adapter, RViz |

    ./setup.sh     # once, and after changing warehouse.yaml or the robot profile
    ./up.sh        # [auto:=true] [operator_confirm:=true] [rviz:=false]
    ./down.sh
    ./restart_warehouse.sh [launch arguments]   # the warehouse side only

`setup.sh` builds `home/`: the demo robot's profile (no depth camera), the
map `Warehouse` drawn by `warehouse_map_gen` from
`warehouse_sim/config/warehouse.yaml`, the parking spot as home, settings with
a simulation-only key. `up.sh` keeps the process groups in `logs/pids`; the
logs are in `logs/`.

Stop the phase-2 simulation (`warehouse_manager warehouse.launch.xml`) first:
both use port 8100.

## What was measured (2026-12-01)

Inbound: receiving → deck loaded → into the bay → the stacker takes the box
to the nearest free cell → the rover backs out and parks, ~70 s.
Outbound: into the bay → the stacker puts the box on the deck → out and to
dispatch → unloaded → park.

Docked pose, from the simulator's ground truth: 1 mm across the bay, 0.9°,
2 cm short along it with a 3 cm docking threshold (now 1.5 cm). AMCL's own
estimate in the bay was 8-14 cm off: the docking does not use it.

Found on the way, in the simulator itself: scans stamped with now() instead
of the time of the odometry they were cast from put AMCL up to 40 cm off
while turning (the Python simulator's odometry comes late at times); and
repeatedly killed `ros2` CLI processes locked a Fast DDS shared-memory port
and froze Nav2, so the simulation runs on UDP only
(`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in `env.sh`). In the rover software:
AMCL standing still never improves a poor fix, so the adapter now asks it to
settle before a trip; and the bay docking server's lifecycle manager starts
3 s late (an answer to its first request was lost).
