# Autonomous service robot and automated warehouse (ROS 2 Jazzy)

Software for an indoor service robot that drives itself to tables and
stations, from the motor controller's serial link up to navigation,
perception and a browser control panel; and, built on it, an automated
warehouse (AS/RS) in which the same robot is the floor robot.

## Status

| Part | State |
| --- | --- |
| Navigation on a map (Nav2, AMCL, EKF), localisation from the lidar scan at start | in use on the robot; 6–12 cm goal accuracy in the acceptance test |
| Mapping (SLAM Toolbox) from the control panel | in use on the robot |
| Browser control panel: map, missions, tables, manual driving, faults; runs at boot as a service and restarts itself | in use on the robot |
| Safety: collision monitor fed by the lidar and the depth camera; drive-fault detection (with the ESP32 firmware v6) | in use on the robot |
| People: YOLO detection, the robot goes round people at walking pace | in use on the robot; going round people verified in simulation |
| Self-recovery: a wheel caught on an obstacle (back off, mark it, carry on); new obstacles learned into the map as static or dynamic | in use on the robot |
| Simulation: one-robot scenario test (10 scenarios), three-robot fleet demo | ready |
| Warehouse: 10 × 10 rack, stacker crane, k-d tree cell index, order manager with web panel | ready, in simulation |
| Warehouse: the real robot software as the floor robot, lidar-based docking at the I/O station | ready, in simulation (about 1 mm across, under 1° in the bay) |
| Depth camera: drop-offs and stairs, "does the robot fit" analysis | planned |
| Warehouse scenario tests and metrics, hardware document | planned |

## Packages

| Package | Language | What it is |
| --- | --- | --- |
| `motor_bridge` | Python | serial bridge to the ESP32 motor controller: velocity commands, odometry, the board's status and drive faults |
| `rover_bringup` | Python | launch files, URDF, Nav2 configuration, the robot profile (`~/.rover/robot.yaml`: dimensions, sensors, speeds) |
| `rover_perception` | Python | people, chairs and tables from the RealSense (YOLO); nearest obstacle from lidar and camera; map changes |
| `rover_web` | Python | the browser control panel and the robot's supervisor (modes, missions, readiness, recovery) |
| `ldlidar_stl_ros2` | C++ | LD19 lidar driver (submodule, a fork with port-wait and data-loss fixes) |
| `warehouse_interfaces` | IDL | messages, services and actions of the warehouse |
| `warehouse_sim` | C++ | rack, stacker, rack index, floor robot model, floor map, simulated lidar |
| `warehouse_manager` | C++ | orders, SQLite inventory, web panel (Boost.Beast) |
| `rover_warehouse` | C++ | the robot as the warehouse's floor robot: I/O bay detection, docking, adapter |

The ESP32 motor controller's firmware is kept in its own repository.

## Hardware

Two-wheel differential drive (24 V encoder motors) with four casters, an
ESP32-S3 motor controller, an LD19 lidar, an Intel RealSense D435 depth
camera, an onboard Ubuntu 24.04 computer.

## Build and test

    git clone --recurse-submodules https://github.com/turalaliyev-az/ROS2.git
    cd ROS2
    source /opt/ros/jazzy/setup.bash
    rosdep install --from-paths src --ignore-src -y
    colcon build
    tools/check_all.sh          # every package's tests, firmware host tests, the robot's Python environment

`tools/check_all.sh` is the release gate: on 2026-12-09, 280 package tests
(C++ with ASan/UBSan where it matters) and the firmware's host tests, all passing.

## Run

- **On the robot:** the systemd user service `rover` starts the control panel at boot
  (`src/rover_web/scripts/install_autostart.sh`); everything else is started from the panel.
- **Simulated robot:** `tools/simulation/demo/up.sh` (panel on port 8090), see
  `tools/simulation/README.md`.
- **Warehouse with the robot software:** `tools/simulation/warehouse/up.sh`
  (warehouse panel on port 8100), see `tools/simulation/warehouse/README.md`.
- **Warehouse alone:** `ros2 launch warehouse_manager warehouse.launch.xml`.

Every simulation runs in its own ROS domain, local to the machine, so it never
reaches a real robot.
