# Simulation

The robot's real software (web server, Nav2, AMCL, collision monitor) on
simulated hardware, on the Texnopark map. Each simulation runs in its own ROS
domain and only on this machine, so it never reaches the real robot.

First, and again after the real map, tables or robot profile change:

    python3 tools/simulation/setup_homes.py

## One robot, by hand

    tools/simulation/demo/up.sh       # the robot at its parking spot, panel on http://localhost:8090
    tools/simulation/demo/down.sh

Give it tables, routes or joystick commands on the panel as on the real robot.
There is no camera, so the panel's people-detection status reads "model file
missing"; the detector still sends (empty) people clouds, which is what lets
the collision monitor release the robot.

## One robot: the scenario test

    cd tools/simulation/demo && source env.sh
    python3 -P harness.py run1        # ~6 min; starts and drives everything itself
    ./down.sh                          # stop the simulation afterwards
    python3 -P bundle.py run1 site     # results + replay into site/ (open site/index.html via a web server)

While it runs, the robot's own panel is at http://localhost:8090. Watch only:
a tap on the map sends the robot elsewhere and spoils the test.

## Three robots: the fleet

    tools/simulation/fleet/fleet_up.sh                       # three robots, ready in ~20 s
    cd tools/simulation/fleet && python3 -P fleet_manager.py --demo
    tools/simulation/fleet/fleet_down.sh

Fleet panel: http://localhost:8095 (order buttons on the right). Robot panels:
http://localhost:8091, 8092, 8093. Without `--demo` the dispatcher only
serves orders given on the panel.
