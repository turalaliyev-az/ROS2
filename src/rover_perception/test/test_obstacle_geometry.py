import math

import numpy as np
import pytest

from rover_perception.obstacle_geometry import (bearing_text, camera_lidar_offset,
                                                distance_to_outline, nearest)

BODY = [(0.3, 0.35), (0.3, -0.35), (-0.3, -0.35), (-0.3, 0.35)]   # clockwise or not: convex


def test_distance_is_from_the_outline_not_the_centre():
    d = distance_to_outline([(1.0, 0.0), (0.0, 1.0), (0.5, 0.5), (0.0, 0.0)], BODY)
    assert d == pytest.approx([0.7, 0.65, math.hypot(0.2, 0.15), 0.0])
    # The other winding gives the same.
    assert distance_to_outline([(1.0, 0.0)], BODY[::-1])[0] == pytest.approx(0.7)


def test_nearest_picks_the_closest_to_the_body():
    d, x, y = nearest([(2.0, 0.0), (0.0, -0.6), (-1.0, 0.0)], BODY)
    assert (d, x, y) == pytest.approx((0.25, 0.0, -0.6))
    assert nearest([], BODY) is None
    # The robot's own parts the lidar sees are not obstacles.
    d, x, y = nearest([(0.25, 0.27), (0.0, 0.0), (1.3, 0.0)], BODY)
    assert (d, x) == pytest.approx((1.0, 1.3))
    assert nearest([(0.1, 0.1)], BODY) is None
    assert nearest([(0.301, 0.27), (1.3, 0.0)], BODY, self_margin=0.03)[1] == pytest.approx(1.3)


def wall(x, ys, z):
    return np.array([(x, y, z) for y in ys])


def test_camera_and_lidar_agree_on_a_wall():
    ys = np.linspace(-0.8, 0.8, 120)
    lidar = wall(2.0, ys, 0.25)[:, :2]
    camera = np.vstack([wall(2.0, ys, z) for z in (0.10, 0.24, 0.25, 0.26, 0.6)])
    off = camera_lidar_offset(lidar, (0.18, 0.0), camera, 0.25)
    assert off['n'] >= 100 and abs(off['along']) < 0.01 and abs(off['across']) < 0.01


def test_a_camera_mounted_elsewhere_than_the_profile_says_shows():
    # The camera really sits 6 cm further back than the profile: it sees the
    # wall 6 cm too far... in the robot's frame, its points land 6 cm beyond.
    ys = np.linspace(-0.8, 0.8, 120)
    lidar = wall(2.0, ys, 0.25)[:, :2]
    camera = wall(2.06, ys, 0.25)
    off = camera_lidar_offset(lidar, (0.18, 0.0), camera, 0.25)
    assert off['along'] == pytest.approx(0.06, abs=0.01) and abs(off['across']) < 0.02


def test_too_little_overlap_is_no_verdict():
    lidar = wall(2.0, np.linspace(-0.1, 0.1, 10), 0.25)[:, :2]
    assert camera_lidar_offset(lidar, (0.18, 0.0), wall(2.0, [0.0], 0.25), 0.25) is None
    assert camera_lidar_offset([], (0.0, 0.0), wall(2.0, [0.0], 0.25), 0.25) is None


def test_bearing_words():
    assert bearing_text(1.0, 0.0) == 'qarşıda'
    assert bearing_text(1.0, 1.0) == 'sol-önda'
    assert bearing_text(1.0, -1.0) == 'sağ-önda'
    assert bearing_text(0.0, -1.0) == 'sağda'
    assert bearing_text(-1.0, 0.01) == 'arxada'
