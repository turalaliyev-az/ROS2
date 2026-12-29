import contextlib
import math
from types import SimpleNamespace

import pytest
from rover_web import goal_check
from rover_web.goal_check import (arrival_report, arrival_text, goal_problem,
                                  narrowest_on_the_way, place_to_stand)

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


def two_boxes(gap):
    """Build a 6 x 6 m floor with two 1 m boxes, `gap` cells of free floor between them."""
    n = 120
    grid = [[0] * n for _ in range(n)]
    left = 60 - gap // 2
    for j in range(50, 70):
        for i in list(range(left - 20, left)) + list(range(left + gap, left + gap + 20)):
            grid[j][i] = 100
    return n, n, [v for row in grid for v in row], (left + gap / 2.0) * RES


def between(gap, passage=0.78, dy=0.0):
    w, h, data, x = two_boxes(gap)
    return goal_problem(RES, w, h, 0.0, 0.0, data, x, 3.0 + dy, 0.25, passage)


def test_between_two_boxes_too_close_for_the_robot():
    # The robot (0.68 m wide) was sent between two boxes 0.7 m apart: accepted,
    # it tried for a minute and a half and gave up without a word why.
    msg = between(14)
    assert msg is not None and 'dar yerdir' in msg
    assert '70 sm' in msg and '78 sm' in msg     # what there is, what it takes
    assert between(20) is None                   # 1 m apart: it drives in
    assert between(16) is None                   # 0.8 m: just enough
    assert between(14, passage=0.0) is None      # not asked for


def test_beside_one_wall_is_not_a_narrow_place():
    # 30 cm off a wall with the hall open behind: it stops a little further off.
    w, h, data = room()
    assert goal_problem(RES, w, h, 0.0, 0.0, data, 1.0, 0.36, 0.25, 0.78) is None
    # In front of the gap's mouth there is room as well.
    assert between(14, dy=0.9) is None


def test_a_goal_too_near_a_wall_moves_to_where_there_is_room():
    w, h, data = room()

    def stand(x, y):
        return place_to_stand(RES, w, h, 0.0, 0.0, data, x, y, 0.78)

    assert stand(1.0, 1.0) == (1.0, 1.0)         # room enough: left where it is
    x, y = stand(1.0, 0.36)                      # 31 cm off the wall's face
    assert abs(x - 1.0) < 0.03
    assert 0.39 <= y - 0.05 <= 0.45              # half the passage, no more
    x, y = stand(0.36, 0.36)                     # in the corner: off both walls
    assert min(x, y) - 0.05 >= 0.385 and math.hypot(x - 0.36, y - 0.36) <= 0.33
    # Between the boxes there is none: goal_problem() refuses that one.
    w, h, data, x = two_boxes(14)
    assert place_to_stand(RES, w, h, 0.0, 0.0, data, x, 3.0, 0.78) == (x, 3.0)


def test_the_narrowest_gap_on_the_way():
    n = 100
    grid = [[0] * n for _ in range(n)]
    for j in range(n):
        if not 40 <= j < 52:
            grid[j][50] = 100      # a wall across, with a 0.6 m door
    data = [v for row in grid for v in row]

    def way(start, goal, cells=data):
        return narrowest_on_the_way(RES, n, n, 0.0, 0.0, cells, start, goal)

    assert way((1.0, 1.0), (4.0, 4.0)) == pytest.approx(0.6, abs=0.06)
    assert way((1.0, 1.0), (1.0, 4.0)) > 1.0             # the same side: no door
    assert way((1.0, 1.0), (9.0, 4.0)) is None           # off the map
    shut = [100 if k % n == 50 else v for k, v in enumerate(data)]
    assert way((1.0, 1.0), (4.0, 4.0), shut) == 0.0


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


def panel_on(cells, w, h):
    """Build the server's side of the check: a map, and a robot 0.68 m wide with its padding."""
    from rover_web.server import Controller
    corner = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))
    grid = SimpleNamespace(info=SimpleNamespace(resolution=RES, width=w, height=h, origin=corner),
                           data=cells)
    c = SimpleNamespace(mode='navigation', robot={'safety': {'padding': 0.02}},
                        robot_geometry={'inscribed_radius': 0.27, 'size': {'width': 0.68}},
                        ros=SimpleNamespace(lock=contextlib.nullcontext(), map_msg=grid))
    c._passage = lambda: Controller._passage(c)
    return c, Controller


def test_a_failed_trip_says_the_way_is_too_narrow():
    n = 100
    wall = [100 if k % n == 50 and not 40 <= k // n < 52 else 0 for k in range(n * n)]
    c, panel = panel_on(wall, n, n)
    report = {'x': 4.0, 'y': 4.0, 'pose': {'x': 1.0, 'y': 1.0, 'yaw': 0.0}}
    text = panel._why_unreachable(c, report)
    assert 'yol dardır' in text and '78 sm' in text
    assert panel._why_unreachable(c, dict(report, x=1.0)) == ''       # nothing narrow there
    assert panel._why_unreachable(c, dict(report, pose=None)) == ''
    assert panel._why_unreachable(c, None) == ''
    c.ros.map_msg = None                                              # mapless driving
    assert panel._why_unreachable(c, report) == ''
    assert panel._place_to_stand(c, 1.0, 1.0) == (1.0, 1.0)


def test_the_panel_refuses_the_gap_and_moves_off_the_wall():
    w, h, data, x = two_boxes(14)
    c, panel = panel_on(data, w, h)
    assert 'dar yerdir' in panel._goal_problem(c, x, 3.0)
    assert panel._goal_problem(c, 1.0, 1.0) is None
    w, h, data = room()
    c, panel = panel_on(data, w, h)
    assert panel._goal_problem(c, 1.0, 0.36) is None
    x, y = panel._place_to_stand(c, 1.0, 0.36)
    assert y == pytest.approx(0.46, abs=0.04)
