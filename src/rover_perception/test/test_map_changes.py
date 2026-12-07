import json
import math

import numpy as np
import pytest

from rover_perception import map_changes as mc
from rover_perception.map_changes import ChangeMap

RES = 0.05
SIZE = 10.0            # a 10 x 10 m room, walls 0.1 m thick along its sides
WALLS = [(0.0, 0.0, SIZE, 0.1), (0.0, SIZE - 0.1, SIZE, SIZE),
         (0.0, 0.0, 0.1, SIZE), (SIZE - 0.1, 0.0, SIZE, SIZE)]
BEAMS = 450            # LD19: 0.8 deg


def saved_map():
    n = int(SIZE / RES)
    occ = np.zeros((n, n), np.int8)
    for x0, y0, x1, y1 in WALLS:
        occ[int(y0 / RES):int(math.ceil(y1 / RES)), int(x0 / RES):int(math.ceil(x1 / RES))] = 100
    return occ


def scan(origin, boxes):
    """Beam angles and ranges from origin against axis-aligned boxes (x0, y0, x1, y1)."""
    angles = np.linspace(-math.pi, math.pi, BEAMS, endpoint=False)
    ranges = np.full(BEAMS, np.inf)
    ox, oy = origin
    for i, a in enumerate(angles):
        dx, dy = math.cos(a), math.sin(a)
        for x0, y0, x1, y1 in boxes:
            t0, t1 = -math.inf, math.inf
            for o, d, lo, hi in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
                if abs(d) < 1e-12:
                    if not lo <= o <= hi:
                        t0, t1 = math.inf, -math.inf
                    continue
                ta, tb = sorted(((lo - o) / d, (hi - o) / d))
                t0, t1 = max(t0, ta), min(t1, tb)
            if t0 <= t1 and t0 > 0:
                ranges[i] = min(ranges[i], t0)
    return angles, ranges


def box(x, y, half=0.2):
    return (x - half, y - half, x + half, y + half)


def drive(m, seconds, origin=(3.0, 3.0), objects=lambda t: [], people=lambda t: (), t0=0.0):
    """Scan at 10 Hz for `seconds`; objects(t) gives the boxes there at time t."""
    t = t0
    for _ in range(int(seconds * 10)):
        angles, ranges = scan(origin, WALLS + list(objects(t)))
        m.update(t, origin, angles, ranges, people(t))
        t += 0.1
    return t


@pytest.fixture
def m():
    return ChangeMap(saved_map(), RES, (0.0, 0.0))


def learned_near(m, x, y, reach=0.4):
    rows, cols = np.nonzero(m.learned)
    if len(rows) == 0:
        return 0
    cx, cy = m.centre_of(rows, cols)
    return int(np.sum(np.hypot(cx - x, cy - y) < reach))


def test_the_map_itself_is_no_change(m):
    drive(m, 30.0)
    assert not m.learned.any() and m.summary()['moving'] == []


def test_a_new_cabinet_becomes_part_of_the_map(m):
    cabinet = box(5.0, 3.0, 0.3)
    t = drive(m, mc.STATIC_AFTER_S - 2.0, objects=lambda t: [cabinet])
    assert not m.learned.any()           # not yet: it might still move
    drive(m, 4.0, objects=lambda t: [cabinet], t0=t)
    assert learned_near(m, 5.0, 3.0) >= 5
    assert m.grid()[m.learned].min() == 100 and (m.grid() == -1).sum() > 0
    s = m.summary()
    assert len(s['learned']) == 1 and abs(s['learned'][0]['x'] - 4.7) < 0.15


def test_a_person_walking_by_never_does(m):
    walker = (lambda t: [box(2.0 + 0.5 * (t % 12), 6.0, 0.15)])   # 0.5 m/s, back and forth
    drive(m, 40.0, objects=walker)
    assert not m.learned.any()
    assert len(m.summary()['moving']) == 1     # seen, and seen to move


def test_a_trolley_that_stops_is_learned_only_after_standing(m):
    def trolley(t):
        x = 2.0 + 0.4 * min(t, 6.0)       # rolls 2.4 m, then stays
        return [box(x, 6.0, 0.25)]
    t = drive(m, 6.0 + mc.STATIC_AFTER_S - 3.0, objects=trolley)
    assert not m.learned.any()
    drive(m, 6.0, objects=trolley, t0=t)
    assert learned_near(m, 4.4, 6.0) > 0 and learned_near(m, 2.5, 6.0) == 0


def test_a_big_box_seen_from_all_sides_as_the_robot_drives_round_it(m):
    # Different faces from different places: its cells are hit, never seen through.
    crate = box(5.0, 5.0, 0.4)
    t = 0.0
    for _ in range(int(mc.STATIC_AFTER_S + 15)):
        for k in range(10):
            a = 2 * math.pi * (t / 40.0)
            origin = (5.0 + 2.0 * math.cos(a), 5.0 + 2.0 * math.sin(a))
            angles, ranges = scan(origin, WALLS + [crate])
            m.update(t, origin, angles, ranges)
            t += 0.1
    assert learned_near(m, 5.0, 5.0, reach=0.6) >= 10
    assert learned_near(m, 5.0, 5.0, reach=0.6) == int(m.learned.sum())   # nothing else


def test_a_person_standing_still_that_the_camera_recognises_is_not(m):
    person = box(6.0, 4.0, 0.15)
    drive(m, 40.0, objects=lambda t: [person], people=lambda t: [(6.0, 4.0)])
    assert not m.learned.any()


def test_a_learned_obstacle_taken_away_is_forgotten(m):
    chair = box(5.0, 5.0, 0.2)
    t = drive(m, mc.STATIC_AFTER_S + 3.0, objects=lambda t: [chair])
    assert learned_near(m, 5.0, 5.0) > 0
    t = drive(m, mc.FREE_AFTER_S - 1.0, t0=t)       # seen through, not long enough yet
    assert learned_near(m, 5.0, 5.0) > 0
    drive(m, 3.0, t0=t)
    assert not m.learned.any()


def test_out_of_sight_it_stays(m):
    cabinet = box(5.0, 3.0, 0.3)
    t = drive(m, mc.STATIC_AFTER_S + 3.0, objects=lambda t: [cabinet])
    n = learned_near(m, 5.0, 3.0)
    # The robot behind a screen: the cabinet hidden, nothing seen through it.
    screen = (3.4, 2.0, 3.5, 4.0)
    drive(m, 10.0, objects=lambda t: [cabinet, screen], t0=t)
    assert learned_near(m, 5.0, 3.0) == n


def test_wall_noise_is_ignored(m):
    # A slightly misplaced wall (localization 8 cm off) is still the wall.
    shifted = [(x0 + 0.08, y0, x1 + 0.08, y1) for x0, y0, x1, y1 in WALLS]
    angles, ranges = scan((3.0, 3.0), shifted)
    for k in range(400):
        m.update(k * 0.1, (3.0, 3.0), angles, ranges)
    assert not m.learned.any()


def test_bumps_mark_the_grid_and_expire(m):
    m.add_bump(4.0, 4.0, wall_time=1000.0)
    grid = m.grid()
    r, c = int(4.0 / RES), int(4.0 / RES)
    assert grid[r, c] == 100 and grid[r, c + 4] == -1
    assert m.summary()['bumps'][0]['x'] == 4.0
    assert not m.expire_bumps(wall_time=1000.0 + mc.BUMP_KEEP_S - 1)
    assert m.expire_bumps(wall_time=1000.0 + mc.BUMP_KEEP_S + 1)
    assert (m.grid() == 100).sum() == 0


def test_kept_on_disk_with_its_map_only(m):
    cabinet = box(5.0, 3.0, 0.3)
    drive(m, mc.STATIC_AFTER_S + 3.0, objects=lambda t: [cabinet])
    m.add_bump(7.0, 7.0, wall_time=5.0)
    data = json.loads(json.dumps(m.to_dict()))
    again = ChangeMap(saved_map(), RES, (0.0, 0.0))
    assert again.load_dict(data)
    assert (again.learned == m.learned).all() and again.bumps == m.bumps
    other = ChangeMap(saved_map()[:100], RES, (0.0, 0.0))
    assert not other.load_dict(data) and not other.learned.any()


def test_clear(m):
    drive(m, mc.STATIC_AFTER_S + 3.0, objects=lambda t: [box(5.0, 3.0, 0.3)])
    m.add_bump(7.0, 7.0)
    m.clear('bumps')
    assert m.learned.any() and m.bumps == []
    m.clear()
    assert not m.learned.any()
