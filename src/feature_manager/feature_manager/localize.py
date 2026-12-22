"""Find the robot on a stored 2D map from one lidar scan (global localization).

slam_toolbox can continue a stored map, but only from a pose it is given. This module finds that
pose: it scores every free place of the map and every heading by how well the scan's end points
land on the map's walls, first coarsely, then finer around the best candidates. Only numpy.

Grids are numpy arrays in OccupancyGrid order: row 0 is the lowest y, column 0 the lowest x.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

import numpy as np

OCCUPIED = 1
FREE = 0
UNKNOWN = -1

COARSE_CELL = 0.1        # m, cell of the coarse search
COARSE_SIGMA = 0.12      # m, how far a scan point may miss a wall in the coarse search
FINE_SIGMA = 0.05
ANGLE_STEP = math.radians(2.0)
COARSE_POINTS = 90       # scan points used in the coarse search
FINE_POINTS = 360
CANDIDATES = 40          # coarse hypotheses that are refined
ROBOT_CLEARANCE = 0.12   # m, the robot centre cannot be closer to a wall
DISTINCT_M = 0.6         # hypotheses closer than this (and DISTINCT_RAD) are the same place
DISTINCT_RAD = math.radians(25)
MIN_SCORE = 0.45         # below: the scan does not match the map anywhere
AMBIGUOUS_RATIO = 0.92   # a second place this good: the map has look-alike places


@dataclass
class Match:
    x: float
    y: float
    yaw: float
    score: float          # mean match of the scan points, 0..1
    second: float         # score of the best other place
    ok: bool
    ambiguous: bool
    message: str

    def to_dict(self):
        return {'x': round(self.x, 3), 'y': round(self.y, 3), 'yaw': round(self.yaw, 4),
                'score': round(self.score, 3), 'second': round(self.second, 3),
                'ok': self.ok, 'ambiguous': self.ambiguous, 'message': self.message}


def _shifted(a: np.ndarray, dy: int, dx: int, fill) -> np.ndarray:
    """a moved by (dy, dx) cells; cells moved in from outside get `fill`."""
    out = np.full_like(a, fill)
    h, w = a.shape
    ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
    xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
    out[yd, xd] = a[ys, xs]
    return out


def likelihood_field(occupied: np.ndarray, cell: float, sigma: float) -> np.ndarray:
    """exp(-d^2 / 2 sigma^2) with d the distance to the nearest occupied cell, up to 3 sigma."""
    reach = max(1, int(math.ceil(3 * sigma / cell)))
    occ = occupied.astype(np.float32)
    field = np.zeros_like(occ)
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            d2 = (dy * dy + dx * dx) * cell * cell
            if d2 > (3 * sigma) ** 2:
                continue
            np.maximum(field, _shifted(occ, dy, dx, 0.0) * math.exp(-d2 / (2 * sigma * sigma)),
                       out=field)
    return field


def _block(grid: np.ndarray, k: int, reduce) -> np.ndarray:
    h, w = (grid.shape[0] // k) * k, (grid.shape[1] // k) * k
    return reduce(grid[:h, :w].reshape(h // k, k, w // k, k), axis=(1, 3))


def _subsample(points: np.ndarray, n: int) -> np.ndarray:
    if len(points) <= n:
        return points
    return points[np.linspace(0, len(points) - 1, n).astype(int)]


class _Level:
    """A likelihood field with its cell size, and scoring of poses against it."""

    def __init__(self, field: np.ndarray, cell: float):
        self.field = field
        self.cell = cell
        self.h, self.w = field.shape
        self.flat = np.concatenate([field.ravel(), np.zeros(1, np.float32)])  # last = outside

    def score(self, xy: np.ndarray, yaw: float, points: np.ndarray) -> np.ndarray:
        """Mean field value under the scan for robot positions xy (M x 2, in cells), one yaw."""
        c, s = math.cos(yaw), math.sin(yaw)
        rotated = points @ np.array([[c, s], [-s, c]], np.float32) / self.cell   # N x 2 cells
        px = np.rint(xy[:, None, 0] + rotated[None, :, 0]).astype(np.int32)
        py = np.rint(xy[:, None, 1] + rotated[None, :, 1]).astype(np.int32)
        inside = (px >= 0) & (px < self.w) & (py >= 0) & (py < self.h)
        index = np.where(inside, py * self.w + px, self.h * self.w)
        return self.flat[index].mean(axis=1)


def localize(grid: np.ndarray, resolution: float, origin: Tuple[float, float],
             points: np.ndarray) -> Match:
    """Robot pose (map frame) at which the scan points (N x 2, robot frame) fit the map best.

    `grid` holds OCCUPIED / FREE / UNKNOWN per cell, `origin` is the map position of cell (0, 0).
    """
    points = np.asarray(points, np.float32)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < 20:
        return Match(0, 0, 0, 0, 0, False, False, 'The lidar scan has too few points.')
    occupied = grid == OCCUPIED
    if not occupied.any():
        return Match(0, 0, 0, 0, 0, False, False, 'The stored map has no walls.')

    # Coarse level: block maximum keeps thin walls, a place counts as free if any part is free
    k = max(1, int(round(COARSE_CELL / resolution)))
    coarse_cell = k * resolution
    coarse = _Level(likelihood_field(_block(occupied, k, np.max), coarse_cell, COARSE_SIGMA),
                    coarse_cell)
    fine = _Level(likelihood_field(occupied, resolution, FINE_SIGMA), resolution)

    # Candidate robot positions: known free, not inside or right at a wall
    near_wall = likelihood_field(occupied, resolution, ROBOT_CLEARANCE / 3) > 1e-3
    allowed = _block((grid == FREE) & ~near_wall, k, np.any)
    cy, cx = np.nonzero(allowed)
    if not len(cx):
        return Match(0, 0, 0, 0, 0, False, False, 'The stored map has no free space.')
    centers = np.stack([cx + 0.5, cy + 0.5], axis=1).astype(np.float32) - 0.5  # cell centres

    sparse = _subsample(points, COARSE_POINTS)
    yaws = np.arange(0, 2 * math.pi, ANGLE_STEP)
    best = np.full(len(centers), -1.0, np.float32)
    best_yaw = np.zeros(len(centers), np.float32)
    for yaw in yaws:
        s = coarse.score(centers, float(yaw), sparse)
        better = s > best
        best[better] = s[better]
        best_yaw[better] = yaw

    # Refine the best coarse hypotheses on the fine field
    dense = _subsample(points, FINE_POINTS)
    order = np.argsort(-best)[:CANDIDATES * 4]
    hypotheses: List[Tuple[float, float, float, float]] = []
    for i in order:
        x = (centers[i, 0] + 0.5) * coarse_cell
        y = (centers[i, 1] + 0.5) * coarse_cell
        if any(_same(x, y, best_yaw[i], h) for h in hypotheses):
            continue
        hypotheses.append(_refine(fine, x, y, float(best_yaw[i]), dense))
        if len(hypotheses) >= CANDIDATES:
            break
    # Refining can move two hypotheses onto the same place: compare only distinct ones
    hypotheses.sort(key=lambda h: -h[3])
    distinct = []
    for h in hypotheses:
        if not any(_same(h[0], h[1], h[2], d) for d in distinct):
            distinct.append(h)
    x, y, yaw, score = distinct[0]
    second = distinct[1][3] if len(distinct) > 1 else 0.0
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    x, y = x + origin[0], y + origin[1]

    if score < MIN_SCORE:
        return Match(x, y, yaw, score, second, False, False,
                     f'The scan matches the map nowhere well (best {score:.0%}). Is the robot '
                     'inside this map?')
    ambiguous = second >= AMBIGUOUS_RATIO * score
    message = f'Robot found (match {score:.0%}).'
    if ambiguous:
        message = (f'Found, but another place fits almost as well ({second:.0%} against '
                   f'{score:.0%}). Check the position on the map.')
    return Match(x, y, yaw, score, second, True, ambiguous, message)


def _same(x, y, yaw, other) -> bool:
    dyaw = abs(math.atan2(math.sin(yaw - other[2]), math.cos(yaw - other[2])))
    return math.hypot(x - other[0], y - other[1]) < DISTINCT_M and dyaw < DISTINCT_RAD


def _refine(level: _Level, x: float, y: float, yaw: float,
            points: np.ndarray) -> Tuple[float, float, float, float]:
    """Hill climbing in x, y (m, relative to the grid) and yaw with shrinking steps."""
    cell = level.cell

    def score(px, py, pyaw):
        return float(level.score(np.array([[px / cell - 0.5, py / cell - 0.5]], np.float32),
                                 pyaw, points)[0])

    best = score(x, y, yaw)
    for step, astep in ((0.06, math.radians(2)), (0.03, math.radians(1)),
                        (0.015, math.radians(0.5)), (cell / 2, math.radians(0.25))):
        improved = True
        while improved:
            improved = False
            for dx, dy, da in ((step, 0, 0), (-step, 0, 0), (0, step, 0), (0, -step, 0),
                               (0, 0, astep), (0, 0, -astep)):
                s = score(x + dx, y + dy, yaw + da)
                if s > best + 1e-6:
                    best, x, y, yaw, improved = s, x + dx, y + dy, yaw + da, True
    return x, y, yaw, best


def grid_from_occupancy(data, width: int, height: int,
                        occupied_thresh: int = 65, free_thresh: int = 25) -> np.ndarray:
    """OccupancyGrid data (-1, 0..100) to OCCUPIED / FREE / UNKNOWN."""
    raw = np.asarray(data, np.int16).reshape(height, width)
    grid = np.full(raw.shape, UNKNOWN, np.int8)
    grid[(raw >= 0) & (raw < free_thresh)] = FREE
    grid[raw >= occupied_thresh] = OCCUPIED
    return grid


def scan_points(ranges, angle_min: float, angle_increment: float, range_min: float,
                range_max: float, laser_to_base: Optional[np.ndarray] = None) -> np.ndarray:
    """End points of a LaserScan in the robot frame (N x 2). laser_to_base is a 4x4 transform."""
    r = np.asarray(ranges, np.float64)
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > max(range_min, 0.05)) & (r < range_max)
    pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum()),
                    np.ones(ok.sum())])
    if laser_to_base is not None:
        pts = laser_to_base @ pts
    return pts[:2].T.astype(np.float32)
