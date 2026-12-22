import math

import pytest
from rover_web import goal_check
from rover_web.goal_check import arrival_report, arrival_text, goal_problem

RES = 0.05


def room():
    """Build a 4 x 3 m map: walls round the edge, a pillar, an unmapped corner."""
    w, h = 80, 60
    grid = [[0] * w for _ in range(h)]
    for i in range(w):
        grid[0][i] = grid[h - 1][i] = 100
    for j in range(h):
        grid[j][0] = grid[j][w - 1] = 100
    for j in range(28, 32):
        for i in range(38, 42):
            grid[j][i] = 100          # pillar around (2.0, 1.5)
    for j in range(45, 59):
        for i in range(65, 79):
            grid[j][i] = -1           # unmapped corner
    return w, h, [v for row in grid for v in row]


def check(x, y, clearance=0.27):
    w, h, data = room()
    return goal_problem(RES, w, h, 0.0, 0.0, data, x, y, clearance)


def test_open_floor_is_fine():
    assert check(1.0, 1.0) is None
    assert check(3.0, 0.8) is None


def test_off_the_map():
    assert 'kənar' in check(-0.5, 1.0)
    assert 'kənar' in check(1.0, 3.5)


def test_on_a_wall_or_obstacle():
    assert 'üstündədir' in check(2.0, 1.5)
    assert 'üstündədir' in check(0.01, 1.0)


def test_unmapped():
    assert 'naməlum' in check(3.6, 2.6)


def test_too_close_to_a_wall():
    msg = check(0.2, 1.0)            # 15 cm from the wall's inner face
    assert msg is not None and 'yaxındır' in msg
    assert check(0.4, 1.0) is None   # 35 cm: enough for a 27 cm half-width
    assert 'yaxındır' in check(2.0, 1.25)   # next to the pillar


def test_arrival_report_measures_distance_and_heading():
    goal = {'x': 2.0, 'y': 1.0, 'yaw': math.radians(170), 'id': 3, 'label': 'A'}
    pose = {'x': 2.03, 'y': 0.96, 'yaw': math.radians(-175)}
    r = arrival_report(goal, pose, 'reached')
    assert r['id'] == 3 and r['label'] == 'A' and r['status'] == 'reached'
    assert r['error_m'] == 0.05
    assert r['error_deg'] == 15.0            # across ±180°, not 345°
    assert r['pose'] == {'x': 2.03, 'y': 0.96, 'yaw': round(math.radians(-175), 3)}
    assert arrival_text(r) == ' — hədəfdən 5 sm, bucaq fərqi 15°'


def test_arrival_report_without_heading_or_pose():
    goal = {'x': 0.0, 'y': 0.0, 'yaw': None}
    r = arrival_report(goal, {'x': 3.0, 'y': 4.0, 'yaw': 0.0}, 'failed')
    assert r['error_m'] == 5.0 and r['error_deg'] is None
    assert arrival_text(r) == ' — hədəfə 5.00 m qaldı'
    r = arrival_report(goal, None, 'canceled')
    assert r['pose'] is None and r['error_m'] is None
    assert arrival_text(r) == ''


def test_a_traverse_is_the_corners_of_its_straight_legs():
    # Nav2 publishes a pose every few cm; two straight legs and a turn.
    leg1 = [(0.05 * i, 0.0) for i in range(41)]               # (0, 0) -> (2, 0)
    leg2 = [(2.0, 0.05 * i) for i in range(1, 31)]            # -> (2, 1.5)
    corners = goal_check.traverse_corners(leg1 + leg2)
    assert corners == [(0.0, 0.0), (2.0, 0.0), (2.0, 1.5)]
    assert goal_check.path_length(corners) == pytest.approx(3.5)
    # A straight line stays one leg, wobbles under the tolerance included.
    wobbly = [(0.05 * i, 0.01 * (-1) ** i) for i in range(60)]
    assert len(goal_check.traverse_corners(wobbly)) == 2
    # Short paths come back as they are.
    assert goal_check.traverse_corners([(1, 2)]) == [(1.0, 2.0)]
    assert goal_check.traverse_corners([]) == []
