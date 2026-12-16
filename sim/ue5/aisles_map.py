"""Lidar-only occupancy and translation matching. All coordinates in AirSim NED."""

import aisles_scene as layout
import numpy as np
from aisles_scene import BASE, FLOOR

CELL = 0.15
ORIGIN = np.array([-12.0, -40.0, -9.0])
SHAPE = (140, 260, 70)
UNKNOWN, FREE, HIT = 0, 1, 2
# Simulation assumptions: swept guard cylinder, latency and available deceleration.
RADIUS, VERTICAL = 0.52, 0.24
DELAY, BRAKE = 0.40, 1.1


class Stop(Exception):
    pass


def xyz(v):
    return np.array([v.x_val, v.y_val, v.z_val])


def transform(raw, pos, q):
    pts = np.asarray(raw).reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(axis=1) & np.any(pts != 0, axis=1)]
    if not len(pts):
        raise Stop("lidar")
    # Quaternion rotates points from sensor (coincident with body) into NED.
    v = q[:3]
    return pos + pts + 2 * np.cross(v, np.cross(v, pts) + q[3] * pts)


def scan_pose(history, stamp):
    # The plugin stamps a completed revolution, pose in LidarData is only the extrinsic.
    mid = stamp - 0.05
    for (t, p, q), (u, r, s) in zip(history, list(history)[1:]):
        if t <= mid < u:
            f = (mid - t) / (u - t)
            if np.dot(s, q) < 0:
                s = -s
            rot = q * (1 - f) + s * f
            return p + (r - p) * f, rot / np.linalg.norm(rot)
    return history[0][1:] if mid <= history[0][0] else history[-1][1:]


def indices(points):
    return np.floor((points - ORIGIN) / CELL).astype(np.int32)


def inside(i):
    return ((i >= 0) & (i < SHAPE)).all(axis=-1)


class Grid:
    def __init__(self):
        self.data = np.zeros(SHAPE, np.uint8)

    def update(self, p, points):
        # Clear only sampled rays, leaving unobserved voxels unknown. Hits persist.
        rays = points[::5] - p
        scale = np.arange(0.08, 4.0, 0.10)[:, None] / np.maximum(
            0.001, np.linalg.norm(rays, axis=1)
        )
        free = indices(p + rays[np.where(scale < 0.98)[1]] * scale[scale < 0.98, None])
        free = tuple(free[inside(free)].T)
        self.data[free] = np.maximum(self.data[free], FREE)
        hits = indices(points)
        self.data[tuple(hits[inside(hits)].T)] = HIT

    def nearby(self, p):
        i = indices(p)
        lo = np.maximum(0, i - 24)
        region = tuple(slice(x, y) for x, y in zip(lo, i + 25))
        return ORIGIN + (np.argwhere(self.data[region] == HIT) + lo + 0.5) * CELL

    def save(self, path):
        np.savez_compressed(path, occupancy=self.data, origin=ORIGIN, cell=CELL)

    @classmethod
    def load(cls, path):
        g = cls()
        with np.load(path) as a:
            if (
                a["cell"] != CELL
                or not np.array_equal(a["origin"], ORIGIN)
                or a["occupancy"].shape != SHAPE
            ):
                raise Stop("map")
            g.data[:] = a["occupancy"]
        return g

    def locate(self, local, candidates):
        # Known heading and launch height, unknown horizontal start among surveyed anchors.
        pts = local[(local[:, 2] < -0.15) & (np.linalg.norm(local, axis=1) < 8)]
        if len(pts) < 100:
            raise Stop("unlocalized")
        ranked = []
        for anchor in candidates:
            best = (-1, None)
            for x in range(-3, 4):
                for y in range(-3, 4):
                    pos = anchor + np.array([x, y, 0]) * 0.10
                    i = indices(pts + pos)
                    score = np.count_nonzero(
                        self.data[tuple(i[inside(i)].T)] == HIT
                    ) / len(i)
                    if score > best[0]:
                        best = score, pos
            ranked.append(best)
        ranked.sort(key=lambda pair: -pair[0])
        self.matches = [(float(score), pos.tolist()) for score, pos in ranked]
        if ranked[0][0] < 0.60:
            raise Stop("unlocalized")
        if len(ranked) > 1 and ranked[0][0] - ranked[1][0] < 0.12:
            raise Stop("ambiguous")
        return ranked[0]


def anchors():
    return [BASE] + [
        np.array([x, y, BASE[2]])
        for y in layout.ROWS
        for x in (layout.LANE, layout.CENTER)
    ]


def clearance(points, p, velocity, command, padding=0.0):
    """Minimum distance to current cylinder and intrusion in its stopping path."""
    d = points[points[:, 2] < FLOOR - 0.14] - p
    if not len(d):
        return float("inf"), False
    radius = RADIUS + padding
    half = VERTICAL + padding
    xy = np.linalg.norm(d[:, :2], axis=1)
    gap = np.hypot(np.maximum(0, xy - radius), np.maximum(0, abs(d[:, 2]) - half)).min()
    for vec in (velocity, command):
        speed = np.linalg.norm(vec)
        # Bound acceleration over one refresh, then brake along the current vector.
        path = vec * (DELAY + speed / (2 * BRAKE))
        t = np.clip((d @ path) / max(1e-8, path @ path), 0, 1)
        near = d - t[:, None] * path
        if np.any(
            (np.linalg.norm(near[:, :2], axis=1) < radius + 0.10)
            & (abs(near[:, 2]) < half + 0.10)
        ):
            return float(gap), True
    return float(gap), False
