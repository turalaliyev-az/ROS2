"""
How far obstacles are from the robot, and whether the camera and the lidar agree (no ROS).

Distances are from the robot's outline (its body, base_footprint frame), not
from its centre: what matters is how close the robot itself gets.

Camera vs lidar: where both see the same surface (the camera's points at the
lidar's height, in front), their distances must match. A mismatch means one
of them sits elsewhere than the robot profile says: the camera's position or
angle needs measuring again. Reported as the median offset along the lidar's
beams (range) and across them (sideways).
"""
import math

import numpy as np
from scipy.spatial import cKDTree

LIDAR_BAND_M = 0.03     # camera points within this of the lidar's height
MATCH_M = 0.15          # a camera point this close to a lidar point sees the same surface
MIN_MATCHES = 40


def distance_to_outline(points, outline):
    """Distance (m) from each point (N x 2) to a convex outline [(x, y)]; 0 inside."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return np.zeros(0)
    poly = np.asarray(outline, dtype=float)
    a = poly
    b = np.roll(poly, -1, axis=0)
    ab = b - a                                            # edges
    ap = pts[:, None, :] - a[None, :, :]
    t = np.clip(np.einsum('nkd,kd->nk', ap, ab) / np.einsum('kd,kd->k', ab, ab), 0.0, 1.0)
    closest = a[None] + t[..., None] * ab[None]
    dist = np.min(np.linalg.norm(pts[:, None, :] - closest, axis=2), axis=1)
    # Inside a convex polygon: on the same side of every edge.
    cross = ab[None, :, 0] * ap[..., 1] - ab[None, :, 1] * ap[..., 0]
    inside = np.all(cross >= 0, axis=1) | np.all(cross <= 0, axis=1)
    dist[inside] = 0.0
    return dist


def nearest(points, outline, self_margin=0.0):
    """
    Nearest point beyond self_margin outside the outline: (distance, x, y), or None.

    Points inside, or within self_margin of it, are the robot itself (the
    lidar sees a part at the body's front-left corner, 1 mm out: 2026-11-25),
    never an obstacle.
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return None
    d = distance_to_outline(pts, outline)
    outside = d > self_margin
    if not outside.any():
        return None
    pts, d = pts[outside], d[outside]
    k = int(np.argmin(d))
    return float(d[k]), float(pts[k, 0]), float(pts[k, 1])


def camera_lidar_offset(lidar_xy, lidar_origin, camera_xyz, lidar_height):
    """
    Compare the camera's points at the lidar's height with the lidar's (base frame).

    Returns {'along': m, 'across': m, 'n': matches} (along: camera farther
    than the lidar is positive) or None with too few matches.
    """
    lidar = np.asarray(lidar_xy, dtype=float).reshape(-1, 2)
    cam = np.asarray(camera_xyz, dtype=float).reshape(-1, 3)
    if len(lidar) == 0 or len(cam) == 0:
        return None
    cam = cam[np.abs(cam[:, 2] - lidar_height) < LIDAR_BAND_M, :2]
    if len(cam) < MIN_MATCHES:
        return None
    d, k = cKDTree(cam).query(lidar, distance_upper_bound=MATCH_M)
    ok = np.isfinite(d)
    if ok.sum() < MIN_MATCHES:
        return None
    lp, cp = lidar[ok], cam[k[ok]]
    ray = lp - np.asarray(lidar_origin, dtype=float)
    ray /= np.linalg.norm(ray, axis=1, keepdims=True)
    diff = cp - lp
    along = np.einsum('nd,nd->n', diff, ray)
    across = ray[:, 0] * diff[:, 1] - ray[:, 1] * diff[:, 0]
    return {'along': round(float(np.median(along)), 3),
            'across': round(float(np.median(across)), 3), 'n': int(ok.sum())}


SECTORS = ((-22.5, 22.5, 'qarşıda'), (22.5, 67.5, 'sol-önda'), (67.5, 112.5, 'solda'),
           (112.5, 157.5, 'sol-arxada'), (-67.5, -22.5, 'sağ-önda'), (-112.5, -67.5, 'sağda'),
           (-157.5, -112.5, 'sağ-arxada'))


def bearing_text(x, y):
    """Where a point is, as the robot sees it: 'qarşıda', 'sağ-önda', ... (Azerbaijani)."""
    a = math.degrees(math.atan2(y, x))
    for lo, hi, word in SECTORS:
        if lo <= a < hi:
            return word
    return 'arxada'
