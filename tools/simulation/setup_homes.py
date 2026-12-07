"""
Create the simulated robots' data folders from the real robot's (~/.rover).

demo/home       one robot: the Texnopark map, its tables, home and profile
fleet/R1..R3    three robots side by side, each with its own parking spot,
                battery file, web port and ROS domain (fleet/robots.json)
Run again whenever the real map, tables or robot profile change.
"""
import json
import os
import shutil

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REAL = os.path.expanduser('~/.rover')
MAP = 'Texnopark'


def make_home(home, park, settings):
    shutil.rmtree(home, ignore_errors=True)
    os.makedirs(os.path.join(home, 'maps'))
    os.makedirs(os.path.join(home, 'tables'))
    for ext in ('pgm', 'yaml'):
        shutil.copy(os.path.join(REAL, 'maps', f'{MAP}.{ext}'), os.path.join(home, 'maps'))
    shutil.copy(os.path.join(REAL, 'tables', f'{MAP}.yaml'), os.path.join(home, 'tables'))
    robot = yaml.safe_load(open(os.path.join(REAL, 'robot.yaml')))
    # No depth camera in the simulator: Nav2 must not wait for its cloud.
    robot.setdefault('camera', {})['enabled'] = False
    yaml.safe_dump(robot, open(os.path.join(home, 'robot.yaml'), 'w'), sort_keys=False)
    yaml.safe_dump({MAP: park}, open(os.path.join(home, 'home.yaml'), 'w'))
    s = yaml.safe_load(open(os.path.join(REAL, 'settings.yaml')))
    # The dispatcher / test decides when to go home; no camera, so no camera approach.
    s.update(settings, active_map=MAP, auto_home=False, table_approach=False)
    yaml.safe_dump(s, open(os.path.join(home, 'settings.yaml'), 'w'))


def battery(folder, percent):
    os.makedirs(folder, exist_ok=True)
    open(os.path.join(folder, 'capacity'), 'w').write(f'{percent}\n')
    open(os.path.join(folder, 'status'), 'w').write('Discharging\n')


demo = os.path.join(HERE, 'demo')
real_home = yaml.safe_load(open(os.path.join(REAL, 'home.yaml')))[MAP]
make_home(os.path.join(demo, 'home'), real_home, {'access_key': 'demo-key-8090'})
battery(os.path.join(demo, 'battery'), 83)

fleet = os.path.join(HERE, 'fleet')
robots = json.load(open(os.path.join(fleet, 'robots.json')))
start_battery = {'R1': 88, 'R2': 64, 'R3': 91}
for i, (rid, r) in enumerate(sorted(robots.items())):
    base = os.path.join(fleet, rid)
    make_home(os.path.join(base, 'home'), {'x': r['x'], 'y': r['y'], 'yaw': r['yaw']},
              {'access_key': f'fleet-{rid.lower()}'})
    battery(os.path.join(base, 'battery'), start_battery.get(rid, 90))
    with open(os.path.join(base, 'env.sh'), 'w') as f:
        f.write(f'''export ROS_DOMAIN_ID={51 + i} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROVER_HOME={base}/home ROVER_BATTERY_DIR={base}/battery ROS_LOG_DIR={base}/ros_log
export PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0
export PYTHONUSERBASE=$HOME/.rover/python   # the robot's own Python packages
export ROBOT_ID={rid} START_X={r["x"]} START_Y={r["y"]} START_YAW={r["yaw"]} FLEET_DIR={fleet} WEB_PORT={r["port"]}
source /opt/ros/jazzy/setup.bash
source /home/tural/ROS2/install/setup.bash
''')
print('demo/home and fleet', ', '.join(sorted(robots)), 'ready')
