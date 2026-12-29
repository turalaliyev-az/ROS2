"""
Can the robot be sent there? A quick look at the map before Nav2 gets a goal (no ROS).

Goals on a wall, in unmapped space, off the map, closer to a wall than the
robot's half-width or between things too close together for it are rejected
up front with the reason, instead of Nav2 failing after minutes of
replanning and recoveries.
"""
import math

import numpy as np
from scipy import ndimage

OCCUPIED = 65   # map_server's occupied threshold (occupancy 0..100)
REACH = 0.3     # m: the planner takes the nearest place it can be, this close to a goal


def goal_problem(resolution, width, height, origin_x, origin_y, data, x, y, clearance,
                 passage=0.0):
    """
    Return why (x, y) is not a valid goal on this occupancy grid, or None if it is.

    clearance: how near a wall the robot's centre can be at all (m).
    passage: the narrowest way between two things the robot drives into (m).
    """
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
    gap = gap_at(grid, resolution, j, i, passage)
    if gap is not None:
        return (f'dar yerdir: maneələrin arası təxminən {gap * 100:.0f} sm, '
                f'robota ən azı {passage * 100:.0f} sm lazımdır')
    return None


def rooms_near(grid, resolution, j, i, passage):
    """
    Get the places within REACH of cell (j, i) and how far each is from any wall.

    Returns places (N x 2, in cells: j, i) and their room (N, metres between
    cell centres), None for the room if no wall is near enough to matter.
    In half cells: the middle of an even gap is on the line between two.
    """
    height, width = grid.shape
    near = int(REACH / resolution + 1e-6)
    r = near + int(math.ceil((passage + resolution) / 2.0 / resolution))
    j0, j1, i0, i1 = max(0, j - r), min(height, j + r + 1), max(0, i - r), min(width, i + r + 1)
    steps = np.arange(-2 * near, 2 * near + 1) / 2.0
    jj, ii = np.meshgrid(steps, steps, indexing='ij')
    here = np.stack([jj.ravel(), ii.ravel()], axis=1)
    here = here[np.hypot(here[:, 0], here[:, 1]) <= near] + (j, i)
    cells = np.floor(here + 0.5).astype(int)
    inside = ((cells >= 0) & (cells < (height, width))).all(axis=1)
    here, cells = here[inside], cells[inside]
    here = here[grid[cells[:, 0], cells[:, 1]] >= 0]
    walls = np.argwhere(grid[j0:j1, i0:i1] >= OCCUPIED) + (j0, i0)
    if not len(walls):
        return here, None
    apart = here[:, None, :] - walls[None, :, :]
    return here, np.hypot(apart[..., 0], apart[..., 1]).min(axis=1) * resolution


def gap_at(grid, resolution, j, i, passage):
    """
    Get the width of the gap cell (j, i) is in, or None if there is room for `passage`.

    Beside one wall the robot just stands a little further off, within REACH
    of the goal. Between two there is nowhere to go: the widest place that
    near is the middle of the gap, as far from one side as from the other.
    """
    _, room = rooms_near(grid, resolution, j, i, passage)
    if room is None:
        return None
    # Between cell centres; a wall's face is half a cell nearer.
    gap = 2.0 * float(room.max()) - resolution
    return gap if gap < passage - 1e-6 else None


def place_to_stand(resolution, width, height, origin_x, origin_y, data, x, y, passage):
    """
    Get the place nearest to (x, y) with room for `passage`: (x, y) itself if it has it.

    Nav2's planner moves a goal too near something by itself, but to the
    first cell the robot's middle can be in: there it is stuck between the
    box and the turn. A step further (never over REACH) it has room. Only
    for goals goal_problem() accepts.
    """
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    at_j, at_i = (y - origin_y) / resolution - 0.5, (x - origin_x) / resolution - 0.5
    places, room = rooms_near(grid, resolution, int(round(at_j)), int(round(at_i)), passage)
    if room is None:
        return x, y
    away = np.hypot(places[:, 0] - at_j, places[:, 1] - at_i)
    enough = room >= (passage + resolution) / 2.0 - 1e-6
    if not enough.any() or enough[away.argmin()]:
        return x, y
    best = np.where(enough, away, np.inf).argmin()
    return (origin_x + (places[best, 1] + 0.5) * resolution,
            origin_y + (places[best, 0] + 0.5) * resolution)


def narrowest_on_the_way(resolution, width, height, origin_x, origin_y, data, start, goal):
    """
    Get the narrowest gap (m) on the widest way from start to goal, (x, y) each.

    To half a cell. 0.0 if the map has no way at all, None if either is off
    the map. Tens of milliseconds on a hall's map: for a failed trip's reason.
    """
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    room = ndimage.distance_transform_edt(grid < OCCUPIED) * resolution
    room[grid < 0] = 0.0
    near = int(REACH / resolution + 1e-6)
    ends = []
    for x, y in (start, goal):
        i = math.floor((x - origin_x) / resolution)
        j = math.floor((y - origin_y) / resolution)
        if not (0 <= i < width and 0 <= j < height):
            return None
        # The roomiest cell this near: neither end's own spot is the way.
        j0, i0 = max(0, j - near), max(0, i - near)
        box = room[j0:j + near + 1, i0:i + near + 1]
        dj, di = np.unravel_index(box.argmax(), box.shape)
        ends.append((j0 + dj, i0 + di))
    a, b = ends
    low, high = 0.0, float(min(room[a], room[b]))
    while high - low > resolution / 4.0:
        middle = (low + high) / 2.0
        parts, _ = ndimage.label(room >= middle, np.ones((3, 3)))
        if parts[a] and parts[a] == parts[b]:
            low = middle
        else:
            high = middle
    return max(0.0, 2.0 * low - resolution / 2.0)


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
