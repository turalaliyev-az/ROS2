import copy
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
from rover_bringup import profile
import yaml

PACKAGE = Path(__file__).resolve().parents[1]


def with_changes(**sections):
    p = copy.deepcopy(profile.DEFAULT)
    for section, values in sections.items():
        p[section].update(values)
    return p


@pytest.fixture
def rover_home(tmp_path, monkeypatch):
    monkeypatch.setenv('ROVER_HOME', str(tmp_path))
    return tmp_path


# ---------------- validate ----------------

def test_default_is_valid():
    p, errors = profile.validate(profile.DEFAULT)
    assert errors == [] and p == profile.DEFAULT


def test_missing_values_fall_back_to_default():
    p, errors = profile.validate({'platform': {'length': 0.6}})
    assert errors == []
    assert p['platform']['length'] == 0.6
    assert p['platform']['width'] == profile.DEFAULT['platform']['width']
    assert profile.validate(None) == (profile.DEFAULT, [])


@pytest.mark.parametrize('value, expected', [
    (True, True), (False, False), ('false', False), ('False', False), ('no', False),
    ('true', True), ('on', True), (0, False), (1, True)])
def test_bools_are_parsed_not_cast(value, expected):
    p, errors = profile.validate({'lidar': {'mask': value}})
    assert errors == [] and p['lidar']['mask'] is expected


@pytest.mark.parametrize('value', ['maybe', 2, None, [1]])
def test_bad_bool_is_an_error(value):
    _, errors = profile.validate({'lidar': {'mask': value}})
    assert len(errors) == 1 and errors[0].startswith('lidar.mask')


@pytest.mark.parametrize('value', [0.0, 5.0, float('nan'), float('inf'), 'abc', None, True])
def test_bad_numbers_are_rejected(value):
    p, errors = profile.validate({'platform': {'length': value}})
    assert len(errors) == 1 and errors[0].startswith('platform.length')
    assert p['platform']['length'] == profile.DEFAULT['platform']['length']


def test_numeric_strings_and_integer_fields():
    p, errors = profile.validate({'platform': {'length': '0.5'},
                                  'drive': {'ticks_per_rev_left': 90.4}})
    assert errors == []
    assert p['platform']['length'] == 0.5
    assert p['drive']['ticks_per_rev_left'] == 90
    assert isinstance(p['drive']['ticks_per_rev_left'], int)


def test_unknown_drive_type_is_rejected():
    _, errors = profile.validate({'drive': {'type': 'mecanum'}})
    assert errors == ["drive.type: 'mecanum'"]


# ---------------- lidar mask ----------------

@pytest.mark.parametrize('mask_from, mask_to, yaw, native', [
    (165, 185, 0, [175.0, 195.0]),   # behind: what the robot used to have hard-coded
    (0, 20, 0, [340.0, 360.0]),      # touching 0 from the left
    (340, 360, 0, [0.0, 20.0]),      # touching 0 from the right
    (340, 0, 0, [0.0, 20.0]),        # same sector, 0 written as 0
    (170, 190, 90, [260.0, 280.0]),  # lidar turned 90 deg left: sector is at its 80..100
    (170, 190, 180, None),           # lidar turned around: sector crosses its own 0
    (350, 10, 0, None),              # crosses 0
    (30, 30, 0, None),               # empty
])
def test_native_mask(mask_from, mask_to, yaw, native):
    lidar = dict(profile.DEFAULT['lidar'], mask_from=mask_from, mask_to=mask_to, yaw=yaw)
    assert profile.native_mask(lidar) == native


def test_inexpressible_mask_is_a_validation_error_only_when_enabled():
    _, errors = profile.validate({'lidar': {'mask': True, 'mask_from': 350, 'mask_to': 10}})
    assert len(errors) == 1 and errors[0].startswith('lidar.mask')
    _, errors = profile.validate({'lidar': {'mask': False, 'mask_from': 350, 'mask_to': 10}})
    assert errors == []


# ---------------- derive ----------------

def test_footprint_includes_wheels_sticking_out():
    d = profile.derive(profile.DEFAULT)
    # Wheels: track 0.63 + width 0.08 -> 0.355 each side; + 0.02 padding.
    assert d['footprint'] == [[0.297, 0.375], [0.297, -0.375], [-0.297, -0.375], [-0.297, 0.375]]
    assert d['size'] == pytest.approx({'length': 0.5945, 'width': 0.75}, abs=1e-3)
    assert d['inscribed_radius'] == 0.297
    assert d['inflation_radius'] >= d['circumscribed_radius']


def test_footprint_follows_offset_rotation_centre():
    # Small wheels close together, so the platform alone sets the length.
    d = profile.derive(with_changes(drive={'center_x': 0.1, 'track': 0.3, 'wheel_width': 0.02,
                                           'wheel_diameter': 0.05, 'wheelbase': 0.1},
                                    safety={'padding': 0.0}))
    xs = [x for x, _ in d['footprint']]
    # Platform 0.45 long, its centre 0.1 m behind the rotation centre.
    assert max(xs) == pytest.approx(0.125) and min(xs) == pytest.approx(-0.325)
    assert d['platform_offset_x'] == -0.1


def test_diff2_has_one_axle():
    d = profile.derive(with_changes(drive={'type': 'diff2'}))
    assert len(d['wheels']) == 2 and all(w['x'] == 0.0 for w in d['wheels'])


def test_sensors_are_relative_to_base_link():
    d = profile.derive(with_changes(lidar={'x': 0.1, 'height': 0.3, 'yaw': 90.0},
                                    drive={'center_x': 0.05}))
    r = profile.DEFAULT['drive']['wheel_diameter'] / 2
    assert d['lidar']['x'] == pytest.approx(0.05)
    assert d['lidar']['z'] == pytest.approx(0.3 - r)
    assert d['lidar']['yaw'] == pytest.approx(1.5708, abs=1e-4)


def test_slip_factor_scales_the_commanded_separation():
    d = profile.derive(with_changes(drive={'turn_slip_factor': 1.5}))
    assert d['wheel_separation_cmd'] == pytest.approx(0.63 * 1.5)


# ---------------- files ----------------

def test_save_and_load_round_trip(rover_home):
    p = with_changes(platform={'length': 0.5})
    saved, errors = profile.save(p)
    assert errors == [] and saved == p
    assert profile.load() == p
    assert not list(rover_home.glob('.*.tmp'))


def test_save_rejects_invalid_and_keeps_the_old_file(rover_home):
    profile.save(profile.DEFAULT)
    saved, errors = profile.save({'platform': {'length': -1}})
    assert saved is None and errors
    assert profile.load() == profile.DEFAULT


def test_load_survives_a_broken_file(rover_home, capsys):
    (rover_home / 'robot.yaml').write_text('platform: {length: [unclosed')
    assert profile.load() == profile.DEFAULT
    (rover_home / 'robot.yaml').write_text('platform: {length: 99}\n')
    assert profile.load() == profile.DEFAULT
    assert 'platform.length' in capsys.readouterr().err


def generated(prof, tmp_path):
    target = tmp_path / 'gen' / 'nav2_params.yaml'
    out = profile.nav2_params(prof, PACKAGE / 'config' / 'nav2_params.yaml', target)
    assert out == str(target)
    return yaml.safe_load(target.read_text())


def test_the_planner_keeps_half_the_robots_width_from_obstacles():
    # Wider than long: the circle inside the planner's footprint is half its width.
    short = profile.derive(profile.validate({'platform': {'length': 0.5, 'width': 0.45},
                                             'drive': {'type': 'diff2', 'track': 0.544}})[0])
    assert short['inscribed_radius'] == 0.27
    front, half_w = profile.planning_footprint(short)[0]
    assert front == half_w == max(y for _, y in short['footprint'])
    assert profile.planning_radius(short) == half_w
    # Longer than wide: as it is.
    long = profile.derive(profile.validate({'platform': {'length': 1.2, 'width': 0.45}})[0])
    assert profile.planning_footprint(long) == long['footprint']
    assert profile.planning_radius(long) == long['inscribed_radius']
    # A drive axle off the platform's centre: the short end is stretched to
    # half the width, so that is still the circle (not the inscribed 0.297).
    offset = profile.derive(profile.validate({'platform': {'length': 1.2},
                                              'drive': {'center_x': 0.4}})[0])
    assert offset['inscribed_radius'] < 0.3
    assert profile.planning_radius(offset) == max(y for _, y in offset['footprint'])


def test_nav2_params_get_the_robots_shape(tmp_path):
    params = generated(profile.DEFAULT, tmp_path)
    d = profile.derive(profile.DEFAULT)
    local = params['local_costmap']['local_costmap']['ros__parameters']
    assert local['footprint'] == profile.footprint_text(d)
    # The planner's costmap has the circle inside the planning outline.
    planner = params['global_costmap']['global_costmap']['ros__parameters']
    assert 'footprint' not in planner and planner['robot_radius'] == 0.375
    for costmap in ('local_costmap', 'global_costmap'):
        p = params[costmap][costmap]['ros__parameters']
        assert p['inflation_layer']['inflation_radius'] == d['inflation_radius']
    monitor = params['collision_monitor']['ros__parameters']
    assert monitor['people']['topic'] == '/perception/people_cloud'
    # Going round people: both costmaps carry them, with a clearing ring.
    for costmap in ('local_costmap', 'global_costmap'):
        p = params[costmap][costmap]['ros__parameters']
        assert p['plugins'].index('people_layer') < p['plugins'].index('inflation_layer')
        layer = p['people_layer']
        assert layer['people']['topic'] == '/perception/people_obstacles'
        assert layer['people']['marking'] and not layer['people']['clearing']
        assert layer['people_clearing']['clearing'] and not layer['people_clearing']['marking']
    # Near people a speed cap; ahead of them a trajectory-aware brake, no fixed stop box.
    near, ahead = monitor['PeopleSlowdown'], monitor['PeopleApproach']
    assert near['action_type'] == 'limit' and near['linear_limit'] == profile.PEOPLE_NEAR_SPEED
    assert near['angular_limit'] == profile.MAX_TURN_RATE
    assert ahead['action_type'] == 'approach'
    assert ahead['time_before_collision'] == profile.PEOPLE_TIME_BEFORE_COLLISION
    assert ahead['footprint_topic'] == '/local_costmap/published_footprint'
    assert 'PeopleStop' not in monitor['polygons']


def test_obstacles_in_3d_with_lidar_and_camera(tmp_path):
    # 2026-11-25: in a 2D layer the lidar's rays wiped low boxes the camera had
    # seen once they were too close for the camera; the wheels ran into them.
    params = generated(profile.DEFAULT, tmp_path)
    for costmap in ('local_costmap', 'global_costmap'):
        layer = params[costmap][costmap]['ros__parameters']['obstacle_layer']
        assert layer['plugin'] == 'nav2_costmap_2d::VoxelLayer'
        assert layer['observation_sources'].split() == ['scan', 'camera_cloud', 'camera_floor']
        lidar_height = profile.DEFAULT['lidar']['height']
        # Low obstacles sit in voxels below the one the lidar's rays clear.
        assert layer['z_resolution'] < lidar_height - layer['camera_cloud']['min_obstacle_height']
        top = layer['z_resolution'] * layer['z_voxels']
        assert top >= layer['camera_cloud']['max_obstacle_height']
        floor = layer['camera_floor']
        assert floor['clearing'] and not floor['marking']
        assert floor['max_obstacle_height'] <= layer['camera_cloud']['min_obstacle_height']
    monitor = params['collision_monitor']['ros__parameters']
    assert 'camera' in monitor['observation_sources']
    assert monitor['FootprintApproach']['sources_names'] == ['scan', 'camera']
    assert monitor['camera']['topic'] == profile.CAMERA_TOPIC


def test_a_robot_without_camera_waits_for_no_camera(tmp_path):
    prof = copy.deepcopy(profile.DEFAULT)
    prof['camera']['enabled'] = False
    params = generated(prof, tmp_path)
    for costmap in ('local_costmap', 'global_costmap'):
        layer = params[costmap][costmap]['ros__parameters']['obstacle_layer']
        assert layer['observation_sources'] == 'scan'
        assert 'camera_cloud' not in layer and 'camera_floor' not in layer
    monitor = params['collision_monitor']['ros__parameters']
    assert monitor['observation_sources'] == ['scan', 'people'] and 'camera' not in monitor
    assert monitor['FootprintApproach']['sources_names'] == ['scan']
    text = (tmp_path / 'gen' / 'nav2_params.yaml').read_text()
    assert profile.CAMERA_TOPIC not in text


def test_terrain_reports_only_until_switched_on(tmp_path):
    # Off by default: Nav2 keeps the raw camera cloud, depth_terrain only reports.
    generated(profile.DEFAULT, tmp_path)
    text = (tmp_path / 'gen' / 'nav2_params.yaml').read_text()
    assert profile.TERRAIN_OBSTACLES not in text and profile.TERRAIN_FLOOR not in text
    assert profile.DEFAULT['terrain']['enabled'] is False


def test_terrain_feeds_the_costmaps_and_the_collision_monitor(tmp_path):
    prof = with_changes(terrain={'enabled': True, 'robot_height': 0.9})
    params = generated(prof, tmp_path)
    for costmap in ('local_costmap', 'global_costmap'):
        layer = params[costmap][costmap]['ros__parameters']['obstacle_layer']
        assert layer['observation_sources'].split() == ['scan', 'camera_cloud', 'camera_floor']
        cloud, floor = layer['camera_cloud'], layer['camera_floor']
        # Everything depth_terrain calls an obstacle counts, up to the robot's height.
        assert cloud['topic'] == profile.TERRAIN_OBSTACLES and cloud['marking']
        assert cloud['min_obstacle_height'] == 0.0 and cloud['max_obstacle_height'] == 0.9
        assert floor['topic'] == profile.TERRAIN_FLOOR
        assert floor['clearing'] and not floor['marking']
        # Drop marks stand 10 cm up: inside the band, and in voxels the lidar does not clear.
        assert cloud['min_obstacle_height'] < 0.10 < cloud['max_obstacle_height']
        assert 0.10 < layer['z_resolution'] * 2 < prof['lidar']['height']
    camera = params['collision_monitor']['ros__parameters']['camera']
    assert camera['topic'] == profile.TERRAIN_OBSTACLES
    assert camera['min_height'] == 0.0 and camera['max_height'] == 0.9
    text = (tmp_path / 'gen' / 'nav2_params.yaml').read_text()
    assert profile.CAMERA_TOPIC not in text


def test_front_stop_is_30_cm_ahead_of_the_nose(tmp_path):
    params = generated(profile.DEFAULT, tmp_path)
    monitor = params['collision_monitor']['ros__parameters']
    stop = monitor['FrontStop']
    assert 'FrontStop' in monitor['polygons'] and stop['action_type'] == 'stop'
    assert stop['sources_names'] == ['scan', 'camera']
    # Its shape comes from rover_depth's front_stop_gate (it follows the arc
    # driven); Jazzy's monitor takes static points or a topic, not both.
    assert 'points' not in stop
    assert stop['polygon_sub_topic'] == '/front_stop/polygon'
    assert stop['polygon_subscribe_transient_local'] is True
    gate = profile.front_stop_gate_params(profile.DEFAULT)
    assert gate['length'] == profile.FRONT_STOP
    assert yaml.safe_load(gate['footprint']) == profile.derive(profile.DEFAULT)['footprint']
    # Table approaches end beyond it.
    assert profile.TABLE_GAP_MIN > profile.FRONT_STOP


def test_front_stop_follows_the_robots_shape():
    prof = with_changes(platform={'length': 0.8})
    footprint = yaml.safe_load(profile.front_stop_gate_params(prof)['footprint'])
    assert footprint == profile.derive(prof)['footprint']
    # 0.8 m long plus 2 cm padding: the nose moves out to 0.42 m.
    assert max(x for x, _ in footprint) == pytest.approx(0.42)


def test_motion_guard_checks_the_robots_outline_against_lidar_and_camera():
    guard = profile.motion_guard_params(profile.DEFAULT)
    assert yaml.safe_load(guard['footprint']) == profile.derive(profile.DEFAULT)['footprint']
    assert guard['decel'] == profile.DECEL and guard['turn_decel'] == profile.TURN_DECEL
    # Terrain reports only by default: the raw cloud, read as the collision monitor does.
    assert guard['camera_topic'] == profile.CAMERA_TOPIC and guard['camera_required'] is True
    assert guard['camera_min_height'] == 0.06
    assert guard['camera_max_height'] == profile.DEFAULT['terrain']['robot_height']
    on = profile.motion_guard_params(with_changes(terrain={'enabled': True, 'robot_height': 0.27}))
    assert on['camera_topic'] == profile.TERRAIN_OBSTACLES
    assert on['camera_min_height'] == 0.0 and on['camera_max_height'] == 0.27


def test_motion_guard_takes_over_the_monitors_approach_zone_when_touching():
    # That zone holds every motion once anything is inside the outline: the
    # guard switches it off then and lets only motions away from it through.
    guard = profile.motion_guard_params(profile.DEFAULT)
    monitor = yaml.safe_load((PACKAGE / 'config' / 'nav2_params.yaml').read_text())
    zone = monitor['collision_monitor']['ros__parameters'][guard['approach_zone']]
    assert guard['approach_zone'] in monitor['collision_monitor']['ros__parameters']['polygons']
    assert zone['action_type'] == 'approach'


def test_motion_guard_without_a_camera_does_not_wait_for_one():
    for guard in (profile.motion_guard_params(with_changes(camera={'enabled': False})),
                  profile.motion_guard_params(profile.DEFAULT, camera=False)):
        assert guard['camera_topic'] == '' and guard['camera_required'] is False


def test_the_learned_layer_does_not_wipe_the_map(tmp_path):
    # Two static layers: without the costmap's own use_maximum the second one
    # overwrites the first, unknown cells too, and the planner loses every
    # wall of the map. Nav2 does not read it under the layer's name.
    source = PACKAGE / 'config' / 'nav2_params.yaml'
    params = yaml.safe_load(Path(profile.nav2_params(profile.DEFAULT, source,
                                                     tmp_path / 'nav.yaml')).read_text())
    for costmap in ('local_costmap', 'global_costmap'):
        p = params[costmap][costmap]['ros__parameters']
        static = [n for n in p['plugins'] if p[n]['plugin'] == 'nav2_costmap_2d::StaticLayer']
        assert profile.LEARNED_LAYER in static
        if len(static) > 1:
            assert p.get('use_maximum') is True
        assert not any('use_maximum' in p[n] for n in static)
    assert params['global_costmap']['global_costmap']['ros__parameters']['plugins'][0] == \
        'static_layer'


def test_the_virtual_borders_are_inflated_like_walls():
    # corridor_layer before the inflation: after it a path could run along a
    # border with half the robot outside.
    params = yaml.safe_load((PACKAGE / 'config' / 'nav2_params.yaml').read_text())
    plugins = params['global_costmap']['global_costmap']['ros__parameters']['plugins']
    assert plugins.index('corridor_layer') < plugins.index('inflation_layer')


def test_mapping_leaves_out_the_learned_layer(tmp_path):
    # Its map comes from map_updater, which runs only with a saved map: in
    # mapping mode the layer would never get one and the planner never plan.
    source = PACKAGE / 'config' / 'nav2_params.yaml'
    nav = yaml.safe_load(Path(profile.nav2_params(profile.DEFAULT, source,
                                                  tmp_path / 'nav.yaml')).read_text())
    mapping = yaml.safe_load(Path(profile.nav2_params(profile.DEFAULT, source,
                                                      tmp_path / 'map.yaml',
                                                      mapping=True)).read_text())
    for costmap in ('local_costmap', 'global_costmap'):
        with_it = nav[costmap][costmap]['ros__parameters']
        without = mapping[costmap][costmap]['ros__parameters']
        assert profile.LEARNED_LAYER in with_it['plugins']
        assert profile.LEARNED_LAYER not in without['plugins']
        assert profile.LEARNED_LAYER not in without
        assert without['plugins'] == [n for n in with_it['plugins'] if n != profile.LEARNED_LAYER]
    assert mapping['collision_monitor'] == nav['collision_monitor']


def test_drops_are_a_plain_switch():
    prof, errors = profile.validate({'terrain': {'drops': 'no'}})
    assert not errors and prof['terrain']['drops'] is False
    assert profile.DEFAULT['terrain']['drops'] is True


def test_no_camera_means_no_terrain(tmp_path):
    prof = with_changes(camera={'enabled': False}, terrain={'enabled': True})
    text = Path(profile.nav2_params(prof, PACKAGE / 'config' / 'nav2_params.yaml',
                                    tmp_path / 'gen' / 'nav2_params.yaml')).read_text()
    assert '/depth/' not in text and profile.CAMERA_TOPIC not in text


@pytest.mark.parametrize('field, value', [('robot_height', 0.05), ('max_step', 0.2),
                                          ('min_drop', 0.0), ('enabled', 'maybe'),
                                          ('drops', 'maybe')])
def test_terrain_values_are_checked(field, value):
    _, errors = profile.validate({'terrain': {field: value}})
    assert errors


def test_camera_switch_is_a_plain_yes_no():
    prof, errors = profile.validate({'camera': {'enabled': 'no'}})
    assert not errors and prof['camera']['enabled'] is False
    assert profile.DEFAULT['camera']['enabled'] is True


def test_the_shipped_params_file_is_the_default_profile():
    # The simulator uses config/nav2_params.yaml as it is: it must say what
    # the launch files would generate for the default robot.
    source = yaml.safe_load((PACKAGE / 'config' / 'nav2_params.yaml').read_text())
    assert profile.apply_profile(copy.deepcopy(source), profile.DEFAULT) == source


# ---------------- speed ----------------

def test_default_top_speed_is_5_kmh():
    assert profile.DEFAULT['drive']['max_speed'] * 3.6 == pytest.approx(5.0, abs=0.01)


@pytest.mark.parametrize('speed', [0.3, 0.8, 1.39, 2.0])
def test_people_brake_time_covers_reacting_and_braking(speed):
    # Up to the highest max_speed a profile may have (LIMITS: 2 m/s).
    assert profile.stopping_distance(speed) / speed <= profile.PEOPLE_TIME_BEFORE_COLLISION


@pytest.mark.parametrize('speed', [0.08, 0.2, 0.3, 0.5])
def test_low_speeds_keep_the_original_tuning(speed):
    assert profile.min_turn_radius(speed) == 0.5
    assert profile.approach_distance(speed) == 0.4


@pytest.mark.parametrize('speed', [0.6, 1.0, 1.39, 2.0])
def test_fast_tuning_follows_the_physics(speed):
    r = profile.min_turn_radius(speed)
    assert speed * speed / r <= profile.LATERAL_ACCEL + 0.01
    # The slow-down before a goal starts at least a braking distance out.
    assert profile.approach_distance(speed) >= speed * speed / (2 * profile.DECEL)


def test_speed_limits_follow_max_speed(tmp_path):
    prof = with_changes(drive={'max_speed': 1.0})
    params = generated(prof, tmp_path)
    smoother = params['velocity_smoother']['ros__parameters']
    assert smoother['max_velocity'] == [1.0, 0.0, profile.MAX_TURN_RATE]
    assert smoother['max_accel'][0] == profile.ACCEL
    assert smoother['max_decel'][0] == -profile.DECEL
    follow = params['controller_server']['ros__parameters']['FollowPath']
    assert follow['regulated_linear_scaling_min_radius'] == profile.min_turn_radius(1.0)
    assert follow['approach_velocity_scaling_dist'] == profile.approach_distance(1.0)
    assert follow['max_lookahead_dist'] >= follow['min_lookahead_dist']
    # Every wheel can reach full speed while turning as fast as allowed.
    d = profile.derive(prof)
    assert d['wheel_speed_cap'] >= 1.0 + profile.MAX_TURN_RATE * d['wheel_separation_cmd'] / 2


@pytest.mark.parametrize('value', [0.0, 5.0])
def test_max_speed_has_limits(value):
    _, errors = profile.validate({'drive': {'max_speed': value}})
    assert errors and errors[0].startswith('drive.max_speed')


def test_xacro_args_are_plain_mappings():
    args = profile.xacro_args(profile.DEFAULT)
    assert 'drive_type:=skid4' in args
    assert all(':=' in a and ' ' not in a for a in args)


@pytest.mark.skipif(shutil.which('xacro') is None, reason='xacro not installed')
@pytest.mark.parametrize('drive_type, wheels', [('skid4', 4), ('diff2', 2)])
def test_urdf_builds_from_the_profile(drive_type, wheels):
    p = with_changes(drive={'type': drive_type}, lidar={'yaw': 90.0})
    urdf = subprocess.run(
        ['xacro', str(PACKAGE / 'urdf' / 'rover.urdf.xacro'), *profile.xacro_args(p)],
        check=True, capture_output=True, text=True, env=dict(os.environ)).stdout
    robot = ET.fromstring(urdf)
    joints = {j.get('name'): j for j in robot.iter('joint')}
    assert sum(1 for n in joints if n.endswith('_wheel_joint')) == wheels
    d = profile.derive(p)
    laser = joints['laser_joint'].find('origin')
    xyz = [float(v) for v in laser.get('xyz').split()]
    assert xyz == pytest.approx([d['lidar']['x'], d['lidar']['y'], d['lidar']['z']], abs=1e-4)
    assert float(laser.get('rpy').split()[2]) == pytest.approx(d['lidar']['yaw'], abs=1e-4)


# The 2026-12-18 robot: hoverboard drive, camera and lidar on the end its
# motors drive away from, measured in the drive's frame.
TURNED = {
    'drive': {'type': 'diff2', 'center_x': 0.17, 'track': 0.522, 'wheel_diameter': 0.165},
    'lidar': {'x': 0.01, 'y': 0.018, 'yaw': 180.0},
    'camera': {'x': -0.246, 'y': -0.0175, 'yaw': 180.0},
}


def test_the_front_is_where_the_camera_looks():
    p, errors = profile.validate(TURNED)
    assert errors == [] and profile.motors_reversed(p)
    d = profile.derive(p)
    assert d['reverse_drive'] is True
    # In the robot's frame the camera is ahead of the rotation centre and
    # looks forward; the lidar faces forward too.
    assert d['camera']['x'] == pytest.approx(0.246 + 0.17)
    assert d['camera']['y'] == pytest.approx(0.0175)
    assert d['camera']['yaw'] == pytest.approx(0.0, abs=1e-9)
    assert d['lidar']['x'] == pytest.approx(-0.01 + 0.17)
    assert d['lidar']['yaw'] == pytest.approx(0.0, abs=1e-9)
    assert d['platform_offset_x'] == pytest.approx(0.17)
    front = max(x for x, _ in d['footprint'])
    assert front == pytest.approx(p['platform']['length'] / 2 + 0.17 + p['safety']['padding'])
    assert profile.derive(profile.validate({})[0])['reverse_drive'] is False


def test_turning_the_platform_round_changes_only_the_motors_direction():
    # The same robot measured from either end of its drive: one robot.
    p, _ = profile.validate(TURNED)
    q = profile.turned_round(p)
    assert not profile.motors_reversed(q)
    assert profile.turned_round(q) == p
    dp, dq = profile.derive(p), profile.derive(q)
    assert dp.pop('reverse_drive') is True and dq.pop('reverse_drive') is False
    for key in ('footprint', 'size', 'inscribed_radius', 'inflation_radius', 'lidar_mask_native'):
        assert dp[key] == dq[key]
    for sensor in ('lidar', 'camera'):
        assert dp[sensor] == pytest.approx(dq[sensor])
    assert profile.xacro_args(p) == profile.xacro_args(q)


def test_the_platform_turned_round_under_the_sensors():
    # What the platform's own frame shows: the sensors at its other end.
    p, _ = profile.validate(TURNED)
    q = profile.remounted(p, motors=True, axle=True)
    assert profile.validate(q) == (q, [])
    assert q['drive'] == p['drive'] and q['platform'] == p['platform']
    assert (q['camera']['x'], q['camera']['y'], q['camera']['yaw']) == (0.246, 0.0175, 0.0)
    assert (q['lidar']['x'], q['lidar']['yaw']) == (-0.01, 0.0)
    dp, dq = profile.derive(p), profile.derive(q)
    assert dp['reverse_drive'] is True and dq['reverse_drive'] is False
    # The axle was at the end away from the camera; now it is at the camera's,
    # and the outline reaches as far behind it as it did ahead.
    assert dq['platform_offset_x'] == pytest.approx(-dp['platform_offset_x'])
    assert max(x for x, _ in dq['footprint']) == pytest.approx(
        -min(x for x, _ in dp['footprint']))
    # Sensors stay where they are over the platform.
    for sensor in ('lidar', 'camera'):
        assert (dq[sensor]['x'] - dq['platform_offset_x']
                == pytest.approx(dp[sensor]['x'] - dp['platform_offset_x']))
        assert dq[sensor]['yaw'] == pytest.approx(dp[sensor]['yaw'])
    assert profile.remounted(q, motors=True, axle=True) == p   # and back again


def test_only_the_motors_or_only_the_axle_the_other_way():
    p, _ = profile.validate(TURNED)
    dp = profile.derive(p)
    motors = profile.derive(profile.remounted(p, motors=True, axle=False))
    assert motors['reverse_drive'] is not dp['reverse_drive']
    assert motors['footprint'] == dp['footprint']
    axle = profile.derive(profile.remounted(p, motors=False, axle=True))
    assert axle['reverse_drive'] is dp['reverse_drive']
    assert axle['platform_offset_x'] == pytest.approx(-dp['platform_offset_x'])
    assert profile.remounted(p, motors=False, axle=False) == p


def test_the_motors_and_the_guard_are_told_how_it_is_mounted():
    p, _ = profile.validate(TURNED)
    q = profile.remounted(p, motors=True, axle=True)
    assert profile.motor_bridge_params(p)['reverse_drive'] is True
    assert profile.motor_bridge_params(q)['reverse_drive'] is False
    # The other end is twice the axle's distance from the middle away: ahead
    # of an axle at the back, behind one at the front.
    assert profile.motion_guard_params(p)['axle_shift'] == pytest.approx(0.34)
    assert profile.motion_guard_params(q)['axle_shift'] == pytest.approx(-0.34)
    four = with_changes(drive={'type': 'skid4', 'center_x': 0.1})
    assert profile.motion_guard_params(four)['axle_shift'] == 0.0


def test_a_sideways_camera_keeps_the_drives_forward():
    for yaw in (90.0, -90.0, 45.0, 0.0):
        assert not profile.motors_reversed(profile.validate({'camera': {'yaw': yaw}})[0])
    for yaw in (91.0, 180.0, -135.0):
        assert profile.motors_reversed(profile.validate({'camera': {'yaw': yaw}})[0])


def test_the_lidars_hidden_sector_turns_with_it():
    p, errors = profile.validate({'lidar': {'mask': True, 'mask_from': 165.0, 'mask_to': 185.0},
                                  'camera': {'yaw': 180.0}})
    assert errors == []
    q = profile.turned_round(p)
    assert (q['lidar']['mask_from'], q['lidar']['mask_to']) == (345.0, 5.0)
    assert q['lidar']['yaw'] == 180.0   # never -180: what the panel shows
    assert profile.native_mask(q['lidar']) == profile.native_mask(p['lidar'])


def test_a_file_from_before_the_camera_front_means_the_same_robot():
    # Measured with the camera's side forward and the drive marked turned round.
    old = {'drive': {'type': 'diff2', 'center_x': -0.17, 'reversed': True},
           'lidar': {'x': -0.01, 'y': -0.018}, 'camera': {'x': 0.246, 'y': 0.0175}}
    p, errors = profile.validate(old)
    assert errors == [] and 'reversed' not in p['drive']
    assert p['drive']['center_x'] == pytest.approx(0.17)
    assert p['camera']['yaw'] == 180.0 and p['camera']['x'] == pytest.approx(-0.246)
    assert profile.derive(p)['reverse_drive'] is True
    # Where everything is on the robot is unchanged.
    was = profile.derive(profile.validate({k: {f: v for f, v in fields.items() if f != 'reversed'}
                                           for k, fields in old.items()})[0])
    now = profile.derive(p)
    assert now['footprint'] == was['footprint']
    assert now['platform_offset_x'] == pytest.approx(was['platform_offset_x'])
    for sensor in ('lidar', 'camera'):
        assert now[sensor] == pytest.approx(was[sensor])
    # A not-reversed one is taken as it is; nonsense is refused.
    assert profile.validate({'drive': {'reversed': False}})[0] == profile.validate({})[0]
    assert profile.validate({'drive': {'reversed': 'maybe'}})[1] == ["drive.reversed: 'maybe'"]


# ---------------- files a power cut damaged ----------------

DAMAGE = {'empty': b'', 'zeros': b'\0' * 200, 'cut': b'platform:\n  length: 0.5\n  wid',
          'not utf-8': b'\xff\xfe\x00 platform', 'another thing': b'- 1\n- 2\n'}


@pytest.mark.parametrize('content', DAMAGE.values(), ids=DAMAGE.keys())
def test_a_damaged_profile_comes_back_from_its_last_good_copy(rover_home, capsys, content):
    p = with_changes(platform={'length': 0.5})
    profile.save(p)
    assert profile.load_checked() == (p, None)   # read well once: copied
    (rover_home / 'robot.yaml').write_bytes(content)
    assert profile.load_checked() == (p, 'restored')
    assert profile.load_checked() == (p, None)   # the file itself is whole again
    assert (rover_home / 'robot.yaml.damaged').read_bytes() == content
    assert 'robot.yaml' in capsys.readouterr().err


def test_a_damaged_profile_without_a_copy_is_told_every_time(rover_home):
    (rover_home / 'robot.yaml').write_bytes(b'\0' * 200)
    for _ in range(2):   # the launch files read it first, the panel after them
        assert profile.load_checked() == (profile.DEFAULT, 'lost')
    profile.save(profile.DEFAULT)
    assert profile.load_checked() == (profile.DEFAULT, None)


def test_no_profile_yet_is_no_damage(rover_home):
    assert profile.load_checked() == (profile.DEFAULT, None)
    assert not list(rover_home.iterdir())


def test_the_copy_is_as_private_as_the_file(rover_home):
    path = rover_home / 'settings.yaml'
    path.write_text('access_key: x\n')
    path.chmod(0o600)
    assert profile.load_yaml(path, {}) == ({'access_key': 'x'}, None)
    assert (rover_home / 'settings.yaml.bak').stat().st_mode & 0o777 == 0o600
