"""
Can the robot be sent there? A quick look at the map before Nav2 gets a goal (no ROS).

Goals on a wall, in unmapped space, off the map or closer to a wall than the
robot's half-width are rejected up front with the reason, instead of Nav2
failing after minutes of replanning and recoveries.
"""
import math

import numpy as np

OCCUPIED = 65   # map_server's occupied threshold (occupancy 0..100)


def goal_problem(resolution, width, height, origin_x, origin_y, data, x, y, clearance):
    """Return why (x, y) is not a valid goal on this occupancy grid, or None if it is."""
    i = math.floor((x - origin_x) / resolution)
    j = math.floor((y - origin_y) / resolution)
    if not (0 <= i < width and 0 <= j < height):
        return 'xəritədən kənardır'
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    value = grid[j, i]
    if value < 0:
        return 'xəritələnməmiş (naməlum) zonadır'
    if value >= OCCUPIED:
        return 'divarın / maneənin üstündədir'
    r = int(math.ceil(clearance / resolution))
    j0, j1, i0, i1 = max(0, j - r), min(height, j + r + 1), max(0, i - r), min(width, i + r + 1)
    jj, ii = np.nonzero(grid[j0:j1, i0:i1] >= OCCUPIED)
    if len(jj):
        dist = np.hypot((jj + j0 - j) * resolution, (ii + i0 - i) * resolution).min()
        if dist < clearance:
            return (f'divara çox yaxındır ({dist * 100:.0f} sm; robotun mərkəzinə '
                    f'{clearance * 100:.0f} sm boş yer lazımdır)')
    return None


def arrival_report(goal, pose, status):
    """
    How close the robot ended to the goal it was sent to (for the map's goal marker).

    goal: {'x', 'y', 'yaw' (or None), ...}, kept in the report; pose: the
    robot's map pose {'x', 'y', 'yaw'} when navigation ended, or None if it
    is not known. status: 'reached', 'failed' or 'canceled'. The errors are
    against the robot's own localization: they show where it believes it
    stopped, so they are as good as the lidar's fit to the map.
    """
    report = dict(goal, status=status, pose=None, error_m=None, error_deg=None)
    if pose is None:
        return report
    report['pose'] = {k: round(float(pose[k]), 3) for k in ('x', 'y', 'yaw')}
    report['error_m'] = round(math.hypot(pose['x'] - goal['x'], pose['y'] - goal['y']), 3)
    if goal.get('yaw') is not None:
        diff = (pose['yaw'] - goal['yaw'] + math.pi) % (2 * math.pi) - math.pi
        report['error_deg'] = round(math.degrees(abs(diff)), 1)
    return report


def arrival_text(report):
    """One line for the event log: ' — hədəfdən 6 sm, bucaq 4°' (empty without a pose)."""
    if report.get('error_m') is None:
        return ''
    if report['status'] == 'reached':
        text = f' — hədəfdən {report["error_m"] * 100:.0f} sm'
        if report.get('error_deg') is not None:
            text += f', bucaq fərqi {report["error_deg"]:.0f}°'
        return text
    return f' — hədəfə {report["error_m"]:.2f} m qaldı'


def traverse_corners(points, tolerance=0.05):
    """
    Reduce a planned path to its traverse: the corners of its straight legs.

    points: [(x, y), ...] as Nav2 publishes it (a pose every few cm). Every
    point dropped is within `tolerance` (m) of the leg kept over it
    (Douglas-Peucker); start and end stay. A Theta* path is straight legs
    already, so this gives back its corners.
    """
    pts = [(float(x), float(y)) for x, y in points]
    if len(pts) < 3:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        a, b = stack.pop()
        (ax, ay), (bx, by) = pts[a], pts[b]
        dx, dy = bx - ax, by - ay
        norm = math.hypot(dx, dy)
        far, far_i = -1.0, None
        for i in range(a + 1, b):
            px, py = pts[i]
            if norm > 1e-9:
                d = abs(dx * (py - ay) - dy * (px - ax)) / norm
            else:
                d = math.hypot(px - ax, py - ay)
            if d > far:
                far, far_i = d, i
        if far_i is not None and far > tolerance:
            keep[far_i] = True
            stack += [(a, far_i), (far_i, b)]
    return [p for p, k in zip(pts, keep) if k]


def path_length(points):
    """Sum the legs of [(x, y), ...] (m)."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
