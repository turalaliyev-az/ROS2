# Autonomous service robot and automated warehouse (ROS 2 Jazzy)

Software for an indoor service robot that drives itself to tables and
stations, from the motor controller's serial link up to navigation,
perception and a browser control panel; and, built on it, an automated
warehouse (AS/RS) in which the same robot is the floor robot.

## Status

| Part | State |
| --- | --- |
| Navigation on a map (Nav2, AMCL, EKF), localisation from the lidar scan at start | in use on the robot; 6–12 cm goal accuracy in the acceptance test |
| Traverse: straight legs to every goal (Theta* pulled straight by `rover_traverse`), kept while clear and drawn again only when an obstacle comes nearer to them than they keep; shown on the panel's map | ready, tested in simulation (2026-12-21) |
| Old map, changed hall: the lidar scan matched against the map keeps AMCL on it (`rover_localization`), things brought in or taken away learned into a localization map; the robot's outline checked along the traverse and places it doesn't fit kept out; out of tight spots by itself (Unwedge); a robot lost on a trip stops, finds itself from the scan and goes on | tested in simulation (2026-12-22), not yet on the robot |
| Robot front = where the depth camera looks: sensor positions entered relative to the drive, motors turned round automatically when the camera is on the drive's back. The platform turned round under the sensors is noticed by the robot itself (18 cm driven, or a turn on the spot), which then stands until one press on the panel corrects its profile | ready, tested in simulation through the real motor_bridge (2026-12-29), not yet on the robot |
| Mapping (SLAM Toolbox) from the control panel | in use on the robot |
| Browser control panel: map, missions, tables, manual driving, faults; runs at boot as a service and restarts itself | in use on the robot |
| Safety: collision monitor fed by the lidar and the depth camera; drive-fault detection (with the ESP32 firmware v6) | in use on the robot |
| People: YOLO detection, the robot goes round people at walking pace | in use on the robot; going round people verified in simulation |
| Self-recovery: a wheel caught on an obstacle (back off, mark it, carry on); new obstacles learned into the map as static or dynamic | in use on the robot |
| Delivery orders: fetch at one saved place, hand over at another against a code, goods brought back when nobody comes (`rover_orders`) | tested in simulation (2026-12-29), not yet on the robot |
| Taught ways: drive a way once by hand, the robot repeats it between virtual borders on its left and right (`rover_tracks`) | tested in simulation (2026-12-29), not yet on the robot |
| Points put down by driving: wherever the driven robot is left standing for 3 s; then it is sent to them, on a map or where there is none yet (`rover_tracks`) | tested in simulation (2026-12-29), not yet on the robot |
| Simulation: one-robot scenario test, three-robot fleet demo | ready |
| Warehouse: 10 × 10 rack, stacker crane, k-d tree cell index, order manager with web panel | ready, in simulation |
| Warehouse: the real robot software as the floor robot, lidar-based docking at the I/O station | ready, in simulation (about 1 mm across, under 1° in the bay) |
| Depth camera: camera pose measured from the floor (Lie-group optimisation), drops and stairs, thresholds, what it passes under, openings against its width (`rover_depth`) | ready, tested on rendered depth images; reporting on the robot, steering decisions once checked on its floors |
| Warehouse scenario tests and metrics, hardware document | planned |

## Packages

| Package | Language | What it is |
| --- | --- | --- |
| `motor_bridge` | Python | serial bridge to the ESP32 motor controller: velocity commands, odometry, the board's status and drive faults |
| `rover_bringup` | Python | launch files, URDF, Nav2 configuration, the robot profile (`~/.rover/robot.yaml`: dimensions, sensors, speeds) |
| `rover_perception` | Python | people, chairs and tables from the RealSense (YOLO); nearest obstacle from lidar and camera; map changes |
| `rover_web` | Python | the browser control panel and the robot's supervisor (modes, missions, readiness, recovery) |
| `rover_depth` | C++ | the depth camera read for driving: floor calibration on SO(3), drops, stairs, thresholds, openings |
| `rover_traverse` | C++ | Nav2 smoother plugin: the planned path pulled into straight legs (the traverse), keeping a set distance off everything; BT nodes `IsTraverseClear` (keeps it until an obstacle comes near or the robot's outline would not fit along it) and `TraverseForGoal`; costmap layer `KeepOutLayer`; recovery behavior `Unwedge` |
| `rover_localization` | C++ | `loc_keeper`: the lidar scan matched against the map (exact distance field, pinned-down check), corrections to AMCL, the localization map learned from what changed in the hall |
| `rover_orders` | C++ | delivery orders: the queue, the hand-over codes, what the robot does next; `rover_web` drives the trips |
| `rover_tracks` | C++ | taught ways: recording, the virtual borders (a costmap layer), what the robot drives next; points put down by driving; `rover_web` drives |
| `rover_files` | C++ | JSON files a power cut leaves whole, for the two above |
| `rover_wifi` | C++ | the robot's own Wi-Fi: a known Wi-Fi when one connects, otherwise (or always) an access point phones join; switched through NetworkManager |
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

## Install on a new laptop

A freshly installed Ubuntu 24.04 (amd64), nothing else needed beforehand:

    sudo apt update && sudo apt install -y git
    git clone --recurse-submodules -b robot-hardening https://github.com/turalaliyev-az/ROS2.git ~/ROS2
    ~/ROS2/tools/setup_new_laptop.sh rover-data-<old-laptop>-<date>.tar.gz

`tools/setup_new_laptop.sh` installs ROS 2 Jazzy and every dependency (rosdep),
Google Chrome for the robot's screen, the robot's Python packages exactly as in
`src/rover_web/config/python.lock` (into `~/.rover/python`, several GB: torch with
CUDA, OpenVINO), builds the workspace, gives the user the serial ports (ESP32,
lidar) and the RealSense, and installs the autostart service. Run it again after a
failure; finished steps are skipped. Restart the laptop once at the end.

People detection runs on an NVIDIA card when there is one; without one on
OpenVINO, which exports its own copy of the model on first start. Measured on
four 3.4 GHz cores, close to an 8th-gen laptop i5, at its 3 Hz CPU rate:
62 % of a core and 210 MB, against 90 % and 640 MB for PyTorch on the CPU.
On a laptop with about 8 GB, plan on 4–4.5 GB for Ubuntu and the robot together.

The robot's own data is not in git: `robot.yaml` (sizes, calibration, where the
sensors sit), maps, tables, home, the people-detector model, the panel settings
and the robot's Wi-Fi. Move it with

    tools/robot_data.sh export          # old laptop: writes rover-data-<host>-<date>.tar.gz
    tools/robot_data.sh import <file>   # new laptop (setup_new_laptop.sh does this when given the file)

The archive holds the panel's access key and the robot's Wi-Fi password: carry
it on a USB stick, never on GitHub. Without it the panel starts with a default
robot and no maps. The same ESP32, lidar and camera keep their port names on
any laptop (they come from the devices' serial numbers).

## Build and test

    git clone --recurse-submodules -b robot-hardening https://github.com/turalaliyev-az/ROS2.git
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
  Its address changes with every Wi-Fi (the robot's screen shows the current one as a
  QR code); `http://<hostname>.local:8080` (mDNS, avahi) stays the same on every
  network. Settings → "Bağlantı" moves the panel's key over to it once. The phone
  must be on the robot's Wi-Fi, and that Wi-Fi must let its devices reach each other.
- **The robot's own Wi-Fi** (user service `rover-wifi`, `src/rover_wifi`): in *auto*
  mode the laptop joins a known Wi-Fi; if none connects within 45 s it opens its own
  network `Rover-XXXX` (2.4 GHz, WPA2, panel at `http://10.42.0.1:8080`) and stays on
  it until asked to look again. *Always* mode keeps the robot's network up everywhere,
  also where a site's Wi-Fi keeps phones apart; the laptop then has no Wi-Fi internet.
  The card can't do both at once (one channel for client + access point, and no 5 GHz
  access point). Mode, name, password and a join QR code: panel → Ayarlar → "Robotun öz
  Wi-Fi-ı"; the robot's screen shows the join code too, and **W pressed twice** on the
  robot's keyboard opens its network (or goes back) when no phone can reach the panel.
  Settings live in `~/.rover/wifi/config.yaml`; no root needed (NetworkManager lets the
  local user share Wi-Fi). The switch is refused while the robot moves.
  The robot's ROS stays inside the computer (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
  in the service), so other machines on a shared Wi-Fi never see its topics.
- **Simulated robot:** `tools/simulation/demo/up.sh` (panel on port 8090), see
  `tools/simulation/README.md`.
- **Warehouse with the robot software:** `tools/simulation/warehouse/up.sh`
  (warehouse panel on port 8100), see `tools/simulation/warehouse/README.md`.
- **Warehouse alone:** `ros2 launch warehouse_manager warehouse.launch.xml`.

Every simulation runs in its own ROS domain, local to the machine, so it never
reaches a real robot.
