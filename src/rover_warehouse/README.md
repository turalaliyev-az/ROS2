# rover_warehouse

The rover as the warehouse's floor robot. Runs next to the rover's own
software (its web server in navigation mode: Nav2, AMCL, the collision
monitor) on the warehouse map, whose frame is the warehouse frame. The
warehouse manager talks to it exactly as it talks to `amr_sim`.

| node | what it does |
| --- | --- |
| `bay_detector` | finds the I/O bay in the lidar scan (`bay_fit.cpp`): first a coarse search (scan points projected across the bay for headings within ±0.2 rad: the two guides show as two peaks 0.85 m apart; then the fence as a peak along it), then robust line fits to the two guide walls give the bay's heading and centre line, the fence across their far end the position along it. Publishes the docked pose in `base_footprint` on `/warehouse/detected_dock_pose`, and `/warehouse/bay/status` (JSON, 2 Hz). The map (through AMCL) only says roughly where to look (up to ~0.3 m and 0.2 rad off); the measurement is the lidar's, ~1 cm. |
| `bay_docking` | `opennav_docking` with one dock type, `io_bay` (`SimpleNonChargingDock`, external detection = `bay_detector`), in the `/warehouse` namespace. Its velocity goes to `cmd_vel_nav`, so through the rover's velocity smoother and collision monitor: Jazzy's stock `docking_server` publishes `cmd_vel` directly, past the collision monitor, so it is not used. Config: `config/bay_docking.yaml`. |
| `rover_adapter` | `/warehouse/amr/go` (AmrGo), `/warehouse/amr/deck` (SetDeck), `/warehouse/amr/state` (AmrState, 20 Hz). Stations by Nav2 `navigate_to_pose`; the bay: Nav2 to the staging pose 1.25 m before it, wait while the stacker's forks are in the bay, `dock_robot`, then `/warehouse/io/set` (docked, with the deck). Leaving: `/warehouse/io/set` undocked first (refused while the forks are in, retried), then `undock_robot` straight back out. Before a trip, if AMCL's spread is over 10 cm, asks AMCL for updates without motion (`request_nomotion_update`, up to 3 s: standing still it does not update by itself); refuses with a drive fault or a spread still over 0.5 m. A drive fault on the way stops it. |

## The I/O bay

Two guide walls 0.90 m apart between centre lines (5 cm thick: 0.85 m
between their faces, 5 cm each side of the 0.75 m wide rover), from 0.40 m
behind the docked rover's centre to the aisle's fence, 0.43 m ahead of it:
the docked rover's nose stays 13 cm short of the fence, its deck under the
stacker's forks. All of it in `warehouse_sim/config/warehouse.yaml`
(`floor.io_x`, `floor.dock_y`, `bay.*`), shared by every node and by the map
generator.

The guides and the fence must be solid at the lidar's height (a mesh fence
would let the lidar through).

## Running it

Simulated (ROS domain 61, nothing of the real robot): see
`tools/simulation/warehouse/README.md`.

With a real rover: the rover in navigation mode on the warehouse map (made
with `warehouse_map_gen`, or mapped and aligned so the map frame is the
warehouse frame), then, in the same ROS domain,

    ros2 launch rover_warehouse warehouse_rover.launch.xml operator_confirm:=true

(`rover_side.launch.xml` alone for the rover's part, when the warehouse
side runs elsewhere).

## Tests

    colcon test --packages-select rover_warehouse

`test_bay_fit`: the bay from the staging pose despite a localisation error,
with the map up to 25 cm and 0.17 rad off, docked between the guides,
without the fence (position along the bay as expected, all else measured),
and refusing walls that are not the bay's.
