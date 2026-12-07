"""
Changes to the saved map: new obstacles, told apart as dynamic or static (no ROS here).

The lidar sees things the saved map doesn't have: people walking by, a
trolley, a cabinet put up since the map was made. Evidence is kept per map
cell, for cells that are free on the saved map and away from its walls:

  hit       a beam ends in the cell: something is there now.
  through   a beam ends well beyond the cell: it is empty now.

A cell hit in every look for STATIC_AFTER_S on end, never seen through, holds
something that stays: static. Its cell becomes a learned obstacle, which both
costmaps carry on top of the saved map and which is kept on disk with it. This
does not depend on where the robot looks from: a big box seen from another
side still has its cells hit, never seen through.

Something that moves leaves its cells behind, and they are soon seen through
(THROUGH_RESET_S): their count starts again, so a person walking by, a trolley
pushed along, never stays long enough in one cell. Neither does anything the
camera recognises as a person (cells within PERSON_M): dynamic, left to the
costmaps' obstacle layers, which forget it once it is gone.

A learned cell that is later seen through for FREE_AFTER_S in all is taken off
again: a chair moved away, someone who stood long. Cells out of sight keep
what they have.

Bumps: where a wheel stalled (from the web server), something too low for the
lidar and the camera. Kept for BUMP_KEEP_S; the sensors can't clear them,
the operator can.
"""
import math
import time

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

OCCUPIED = 65          # map value from which a cell is a wall (map_server's 0.65)
NEAR_WALL_M = 0.20     # hits this close to a map wall are the wall (localization noise)
MAX_RANGE_M = 6.0      # farther lidar points are too sparse and too uncertain
STATIC_AFTER_S = 15.0  # hit for this long on end, never seen through: static
MIN_HITS = 10          # ...in at least this many scans
HIT_SHARE = 0.25       # ...and in this share of all scans since (out of sight part of the time)
GAP_S = 20.0           # not hit for this long (out of sight): the count starts again
THROUGH_RESET_S = 0.3  # seen through this long: the cell was vacated, the count starts again
FREE_MARGIN_M = 0.15   # a beam ending this far beyond a cell saw through it
FREE_AFTER_S = 3.0     # a learned cell seen through this long in all is taken off
PERSON_M = 0.7         # cells this close to a recognised person never count
LINK_M = 0.20          # points closer than this belong to one object (for the panel)
MIN_POINTS = 3
GROUP_M = 0.15         # learned cells this close are one object (for the panel)
FRESH_S = 1.0          # an object most of whose cells are this new is moving
BUMP_RADIUS_M = 0.10
BUMP_KEEP_S = 3600.0


class ChangeMap:
    """Learned obstacles and per-cell evidence over one saved map."""

    def __init__(self, occupancy, resolution, origin):
        """occupancy: rows = y, columns = x, values -1 / 0..100 (OccupancyGrid data)."""
        occ = np.asarray(occupancy, dtype=np.int16)
        self.shape = occ.shape
        self.res = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))
        walls = occ >= OCCUPIED
        if walls.any():
            dist = ndimage.distance_transform_edt(~walls) * self.res
        else:
            dist = np.full(self.shape, np.inf)
        # Only these cells can hold a change: free on the map, clear of its walls.
        self.watch = (dist > NEAR_WALL_M) & (occ >= 0)
        self.learned = np.zeros(self.shape, bool)
        self.first = np.zeros(self.shape, np.float64)   # start of the cell's run of hits (0: none)
        self.last = np.zeros(self.shape, np.float64)    # its last hit
        self.hits = np.zeros(self.shape, np.uint16)
        self.first_scan = np.zeros(self.shape, np.int64)  # scan count at the run's start
        self.scans = 0
        self.through = np.zeros(self.shape, np.float32)  # seconds seen through since the last hit
        self.bumps = []        # {'x', 'y', 't'} (t: time.time())
        self.moving = []       # objects moving now: {'x', 'y'}
        self.version = 0       # bumped whenever the published grid changes
        self._last_scan_t = None

    # ---------------- cells ----------------

    def cell_of(self, xy):
        """Cell (row, col) indices of map points xy (N x 2); -1 outside the map."""
        col = np.floor((xy[:, 0] - self.origin[0]) / self.res).astype(int)
        row = np.floor((xy[:, 1] - self.origin[1]) / self.res).astype(int)
        inside = (row >= 0) & (row < self.shape[0]) & (col >= 0) & (col < self.shape[1])
        return np.where(inside, row, -1), np.where(inside, col, -1)

    def centre_of(self, rows, cols):
        x = self.origin[0] + (np.asarray(cols) + 0.5) * self.res
        y = self.origin[1] + (np.asarray(rows) + 0.5) * self.res
        return x, y

    def _reset(self, rows, cols):
        self.first[rows, cols] = 0.0
        self.hits[rows, cols] = 0
        self.through[rows, cols] = 0.0

    # ---------------- one lidar scan ----------------

    def update(self, now, origin, angles, ranges, people=()):
        """
        Take one scan, already in the map frame; True if the learned cells changed.

        origin: the lidar's (x, y); angles: each beam's direction in the map
        frame (rad), evenly spaced; ranges: m (inf / nan / 0: no return);
        people: map (x, y) of people the camera sees now.
        """
        angles = np.asarray(angles, dtype=float)
        ranges = np.asarray(ranges, dtype=float)
        dt = 0.1 if self._last_scan_t is None else min(0.3, max(0.0, now - self._last_scan_t))
        self._last_scan_t = now
        self.scans += 1
        changed = self._look_through(origin, angles, ranges, dt)

        ok = np.isfinite(ranges) & (ranges > 0.05) & (ranges < MAX_RANGE_M)
        pts = np.stack([origin[0] + ranges[ok] * np.cos(angles[ok]),
                        origin[1] + ranges[ok] * np.sin(angles[ok])], axis=1)
        rows, cols = self.cell_of(pts)
        keep = rows >= 0
        keep[keep] = self.watch[rows[keep], cols[keep]]
        pts, rows, cols = pts[keep], rows[keep], cols[keep]

        people = np.asarray(people, dtype=float).reshape(-1, 2)
        if len(people) and len(pts):
            near = cKDTree(people).query(pts, distance_upper_bound=PERSON_M)[0] < PERSON_M
            self._reset(rows[near], cols[near])
            pts, rows, cols = pts[~near], rows[~near], cols[~near]

        if len(rows):
            cells = np.unique(rows * self.shape[1] + cols)
            r, c = np.divmod(cells, self.shape[1])
            stale = (now - self.last[r, c]) > GAP_S
            self._reset(r[stale], c[stale])
            new = self.first[r, c] == 0.0
            self.first[r[new], c[new]] = now
            self.first_scan[r[new], c[new]] = self.scans
            self.hits[r, c] = np.minimum(self.hits[r, c].astype(np.int32) + 1, 65535)
            self.last[r, c] = now
            self.through[r, c] = 0.0
            looks = self.scans - self.first_scan[r, c] + 1
            ready = ((now - self.first[r, c]) >= STATIC_AFTER_S) & ~self.learned[r, c] & \
                (self.hits[r, c] >= np.maximum(MIN_HITS, HIT_SHARE * looks))
            if ready.any():
                self.learned[r[ready], c[ready]] = True
                changed = True
        self.moving = self._moving(now, pts, rows, cols)
        if changed:
            self.version += 1
        return changed

    def _look_through(self, origin, angles, ranges, dt):
        """Beams that end well beyond a counted or learned cell saw it empty."""
        rows, cols = np.nonzero((self.first > 0.0) | self.learned)
        if len(rows) == 0 or len(angles) < 2:
            return False
        x, y = self.centre_of(rows, cols)
        dx, dy = x - origin[0], y - origin[1]
        dist = np.hypot(dx, dy)
        near = dist < MAX_RANGE_M
        rows, cols, dist = rows[near], cols[near], dist[near]
        if len(rows) == 0:
            return False
        bearing = np.arctan2(dy[near], dx[near])
        # Nearest beam to each cell: a scan's beams are evenly spaced.
        inc = float(np.median(np.diff(angles)))
        if abs(inc) < 1e-6:
            return False
        offset = np.angle(np.exp(1j * (bearing - angles[0])))   # -pi..pi
        k = np.round(offset / inc).astype(int)
        k = np.where(k < 0, k + int(round(2 * math.pi / abs(inc))), k)
        inside = (k >= 0) & (k < len(angles))
        beam = np.clip(k, 0, len(angles) - 1)
        miss = np.abs(np.angle(np.exp(1j * (bearing - angles[beam]))))
        r = ranges[beam]
        seen = inside & (miss <= abs(inc)) & np.isfinite(r) & (r > 0.05) & \
            (r > dist + FREE_MARGIN_M)
        rows, cols = rows[seen], cols[seen]
        self.through[rows, cols] += dt
        counted = self.first[rows, cols] > 0.0
        vacated = counted & (self.through[rows, cols] >= THROUGH_RESET_S) & \
            ~self.learned[rows, cols]
        self._reset(rows[vacated], cols[vacated])
        gone = self.learned[rows, cols] & (self.through[rows, cols] >= FREE_AFTER_S)
        if gone.any():
            self.learned[rows[gone], cols[gone]] = False
            self._reset(rows[gone], cols[gone])
            return True
        return False

    def _moving(self, now, pts, rows, cols):
        """Objects in this scan most of whose cells are newly hit: moving now."""
        if len(pts) < MIN_POINTS:
            return []
        parent = list(range(len(pts)))

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        for i, j in cKDTree(pts).query_pairs(LINK_M):
            a, b = find(i), find(j)
            if a != b:
                parent[a] = b
        groups = {}
        for i in range(len(pts)):
            groups.setdefault(find(i), []).append(i)
        out = []
        for idx in groups.values():
            if len(idx) < MIN_POINTS or self.learned[rows[idx], cols[idx]].any():
                continue
            fresh = (now - self.first[rows[idx], cols[idx]]) < FRESH_S
            if fresh.mean() > 0.5:
                p = pts[idx]
                out.append({'x': round(float(p[:, 0].mean()), 2),
                            'y': round(float(p[:, 1].mean()), 2)})
        return out

    # ---------------- bumps ----------------

    def add_bump(self, x, y, wall_time=None):
        """Remember where a wheel stalled on something the sensors can't see."""
        self.bumps.append({'x': round(float(x), 3), 'y': round(float(y), 3),
                           't': wall_time if wall_time is not None else time.time()})
        self.version += 1

    def expire_bumps(self, wall_time=None):
        """Drop bumps older than BUMP_KEEP_S; True if any went."""
        now = wall_time if wall_time is not None else time.time()
        keep = [b for b in self.bumps if now - b['t'] < BUMP_KEEP_S]
        if len(keep) != len(self.bumps):
            self.bumps = keep
            self.version += 1
            return True
        return False

    def clear(self, what='all'):
        """Forget learned obstacles ('learned'), bumps ('bumps') or both ('all')."""
        if what in ('all', 'learned'):
            self.learned[:] = False
            self.first[:] = 0.0
            self.hits[:] = 0
            self.through[:] = 0.0
        if what in ('all', 'bumps'):
            self.bumps = []
        self.version += 1

    # ---------------- output ----------------

    def grid(self):
        """Return the map updates layer: 100 learned or bump, -1 (no information) elsewhere."""
        out = np.full(self.shape, -1, np.int8)
        out[self.learned] = 100
        reach = int(math.ceil(BUMP_RADIUS_M / self.res))
        for b in self.bumps:
            rows, cols = self.cell_of(np.array([[b['x'], b['y']]]))
            if rows[0] < 0:
                continue
            for dr in range(-reach, reach + 1):
                for dc in range(-reach, reach + 1):
                    r, c = rows[0] + dr, cols[0] + dc
                    if 0 <= r < self.shape[0] and 0 <= c < self.shape[1] and \
                            math.hypot(dr, dc) * self.res <= BUMP_RADIUS_M:
                        out[r, c] = 100
        return out

    def summary(self):
        """Learned obstacles, bumps and what moves now, for the web panel."""
        # Cells of one object can be a beam's spacing apart (far from the
        # lidar): group cells within GROUP_M of each other.
        near = ndimage.binary_dilation(self.learned, iterations=int(GROUP_M / self.res))
        labels, _ = ndimage.label(near, structure=np.ones((3, 3)))
        labels[~self.learned] = 0
        learned = []
        for k, sl in enumerate(ndimage.find_objects(labels), start=1):
            if sl is None:
                continue
            rows, cols = np.nonzero(labels[sl] == k)
            x, y = self.centre_of(rows + sl[0].start, cols + sl[1].start)
            learned.append({'x': round(float(x.mean()), 2), 'y': round(float(y.mean()), 2),
                            'w': round((sl[1].stop - sl[1].start) * self.res, 2),
                            'h': round((sl[0].stop - sl[0].start) * self.res, 2),
                            'cells': int(len(rows))})
        return {'learned': learned, 'bumps': list(self.bumps), 'moving': list(self.moving)}

    # ---------------- on disk ----------------

    def geometry(self):
        return {'rows': self.shape[0], 'cols': self.shape[1], 'res': self.res,
                'origin': [round(self.origin[0], 4), round(self.origin[1], 4)]}

    def to_dict(self):
        rows, cols = np.nonzero(self.learned)
        return {'geometry': self.geometry(),
                'learned': [[int(r), int(c)] for r, c in zip(rows, cols)],
                'bumps': list(self.bumps)}

    def load_dict(self, data):
        """Take saved changes back; False (nothing taken) if they belong to another map."""
        if not isinstance(data, dict) or data.get('geometry') != self.geometry():
            return False
        for r, c in data.get('learned', []):
            if 0 <= r < self.shape[0] and 0 <= c < self.shape[1]:
                self.learned[r, c] = True
        self.bumps = [b for b in data.get('bumps', [])
                      if isinstance(b, dict) and {'x', 'y', 't'} <= set(b)]
        self.version += 1
        return True
