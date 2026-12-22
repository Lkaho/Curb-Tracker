"""
Planar geometry of curb lines.

A curb line is the road-side edge of a curb, in the driving direction: the curb
and the pavement lie on its left, the road on its right. Route builds one from
straight lines and circular arcs and gives exact poses along it; CurbLine
answers the queries of the evaluation on a sampled line (closest point, signed
lateral offset, arc length).

Lateral offsets are positive to the left of the driving direction.
"""

import bisect
import math

import numpy as np


class Route:
    """
    Path made of straight lines and circular arcs.

    segments: sequence of ('line', length [m]) and ('arc', radius [m],
    angle [deg]); a positive angle turns left, a negative one right.
    start: pose (x, y, yaw) at arc length 0.
    closed: the route is a loop; its end pose must be its start pose.
    """

    #: Largest distance [m] and heading difference [rad] between the two ends
    #: of a closed route.
    CLOSE_TOLERANCE = 1e-6

    def __init__(self, segments, start=(0.0, 0.0, 0.0), closed=False):
        x, y, yaw = (float(v) for v in start)
        self.start = (x, y, yaw)
        self.closed = bool(closed)
        self._segments = []  # (s0, x0, y0, yaw0, curvature, length)
        s = 0.0
        for segment in segments:
            kind = segment[0]
            if kind == 'line':
                length, kappa = float(segment[1]), 0.0
            elif kind == 'arc':
                radius, angle = float(segment[1]), math.radians(float(segment[2]))
                if radius <= 0:
                    raise ValueError('arc radius must be positive')
                length, kappa = radius * abs(angle), math.copysign(1.0 / radius, angle)
            else:
                raise ValueError(f'unknown segment kind {kind!r}')
            if length <= 0:
                raise ValueError('segments must have a positive length')
            self._segments.append((s, x, y, yaw, kappa, length))
            x, y, yaw = _advance(x, y, yaw, kappa, length)
            s += length
        if not self._segments:
            raise ValueError('a route needs at least one segment')
        self.length = s
        self.end = (x, y, yaw)
        self._starts = [seg[0] for seg in self._segments]
        if self.closed:
            gap = math.hypot(x - self.start[0], y - self.start[1])
            turn = abs(wrap_angle(yaw - self.start[2]))
            if gap > self.CLOSE_TOLERANCE or turn > self.CLOSE_TOLERANCE:
                raise ValueError(f'closed route does not close: gap {gap:.3g} m, '
                                 f'heading difference {turn:.3g} rad')

    @property
    def breakpoints(self):
        """Arc lengths where the segments start and end."""
        return self._starts + [self.length]

    def pose(self, s):
        """
        Pose (x, y, yaw, curvature) at arc length s.

        s is wrapped on a closed route and clamped to [0, length] otherwise. At
        the joint of two segments the curvature is that of the second one.
        """
        s = s % self.length if self.closed else min(max(s, 0.0), self.length)
        i = max(bisect.bisect_right(self._starts, s) - 1, 0)
        s0, x, y, yaw, kappa, _ = self._segments[i]
        return (*_advance(x, y, yaw, kappa, s - s0), kappa)

    def point(self, s, offset=0.0):
        """Point (x, y) at arc length s and at a lateral offset (left positive)."""
        x, y, yaw, _ = self.pose(s)
        return x - offset * math.sin(yaw), y + offset * math.cos(yaw)

    def knots(self, s0=0.0, s1=None, arc_step=0.25, line_step=math.inf):
        """
        Increasing arc lengths from s0 to s1 for a polyline of the route: both
        ends, the segment joints between them, and points at most arc_step
        apart on arcs and line_step apart on lines.
        """
        s1 = self.length if s1 is None else s1
        if not 0.0 <= s0 < s1 <= self.length + 1e-9:
            raise ValueError(f'invalid range [{s0}, {s1}] on a route of {self.length} m')
        values = [s0]
        for start, _, _, _, kappa, length in self._segments:
            a, b = max(start, s0), min(start + length, s1)
            if b - a <= 1e-9:
                continue
            step = line_step if kappa == 0.0 else arc_step
            n = max(1, math.ceil((b - a) / step - 1e-9)) if math.isfinite(step) else 1
            values.extend(a + (b - a) * (i + 1) / n for i in range(n))
        return values

    def sample(self, step=0.1):
        """
        (N, 5) array of rows (s, x, y, yaw, curvature), at most step apart, with
        a row at every segment joint.
        """
        if step <= 0:
            raise ValueError('step must be positive')
        knots = self.knots(arc_step=step, line_step=step)
        rows = [(s, *self.pose(s)) for s in knots[:-1]]
        # The end, not pose(length): that is the start again on a closed route.
        rows.append((self.length, *self.end, self._segments[-1][4]))
        return np.array(rows, dtype=float)

    def line(self, offset=0.0, step=0.1):
        """CurbLine of the route at a lateral offset (left positive)."""
        rows = self.sample(step)
        points = np.column_stack((rows[:, 1] - offset * np.sin(rows[:, 3]),
                                  rows[:, 2] + offset * np.cos(rows[:, 3])))
        return CurbLine(points[:-1] if self.closed else points, closed=self.closed)


def _advance(x, y, yaw, kappa, ds):
    """Pose after driving ds along a line (kappa = 0) or an arc."""
    if kappa == 0.0:
        return x + ds * math.cos(yaw), y + ds * math.sin(yaw), yaw
    end = yaw + kappa * ds
    return (x + (math.sin(end) - math.sin(yaw)) / kappa,
            y - (math.cos(end) - math.cos(yaw)) / kappa, end)


#: Points that CurbLine.project_many() handles at once.
PROJECT_BLOCK = 256
#: Added to the distance within which project_many() looks at segments [m], so
#: that rounding cannot exclude the segment with the closest point.
NEAR_MARGIN = 1e-9


class CurbLine:
    """
    Polyline with arc length, for nearest-point queries.

    points: (N, 2) points in the driving direction. closed: the last point is
    joined to the first one (a loop).
    """

    def __init__(self, points, closed=False):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        if len(points) < 2:
            raise ValueError('a curb line needs at least two points')
        self.closed = bool(closed)
        self.points = points
        ends = np.roll(points, -1, axis=0) if self.closed else points[1:]
        self._a = points if self.closed else points[:-1]
        self._d = ends - self._a
        self._len = np.hypot(self._d[:, 0], self._d[:, 1])
        if np.any(self._len <= 0):
            raise ValueError('consecutive points of a curb line must differ')
        self._s = np.concatenate(([0.0], np.cumsum(self._len)))
        self.length = float(self._s[-1])

    def project(self, x, y):
        """
        Closest point of the line to (x, y).

        Returns (s, lateral, yaw): arc length of the closest point, signed
        distance of (x, y) from the line (positive on its left, the curb side;
        negative on its right, the road side) and direction of the line there.
        """
        px, py = x - self._a[:, 0], y - self._a[:, 1]
        t = np.clip((px * self._d[:, 0] + py * self._d[:, 1]) / self._len ** 2, 0.0, 1.0)
        dx, dy = px - t * self._d[:, 0], py - t * self._d[:, 1]
        i = int(np.argmin(dx * dx + dy * dy))
        distance = math.hypot(dx[i], dy[i])
        cross = self._d[i, 0] * py[i] - self._d[i, 1] * px[i]
        return (float(self._s[i] + t[i] * self._len[i]), math.copysign(distance, cross),
                math.atan2(self._d[i, 1], self._d[i, 0]))

    def project_many(self, points):
        """project() of every row of an (N, 2) array, as an (N, 3) array."""
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        result = np.empty((len(points), 3))
        # All points of a block against the segments near the block at once;
        # blocks bound the size of the (points x segments) arrays.
        for start in range(0, len(points), PROJECT_BLOCK):
            block = points[start:start + PROJECT_BLOCK]
            near = self._segments_near(block)
            a, d = self._a[near], self._d[near]
            px = block[:, :1] - a[:, 0]
            py = block[:, 1:] - a[:, 1]
            t = np.clip((px * d[:, 0] + py * d[:, 1]) / self._len[near] ** 2, 0.0, 1.0)
            dx, dy = px - t * d[:, 0], py - t * d[:, 1]
            column = np.argmin(dx * dx + dy * dy, axis=1)
            row = np.arange(len(block))
            i = near[column]
            cross = self._d[i, 0] * py[row, column] - self._d[i, 1] * px[row, column]
            rows = result[start:start + len(block)]
            rows[:, 0] = self._s[i] + t[row, column] * self._len[i]
            rows[:, 1] = np.copysign(np.hypot(dx[row, column], dy[row, column]), cross)
            rows[:, 2] = np.arctan2(self._d[i, 1], self._d[i, 0])
        return result

    def _segments_near(self, block):
        """
        Indices of the segments that can hold the closest point of a point of
        the block, in ascending order.

        With c the middle of the block, r the largest distance of its points
        from c and D(j) the distance of c from segment j: a point p of the block
        is at most r + min(D) from the line, so the segment with its closest
        point q has D(j) <= |c - p| + |p - q| <= min(D) + 2 r. For points that
        are close together (the outline of the vehicle, a detected path) these
        are a few segments of a long line.
        """
        centre = 0.5 * (block.min(axis=0) + block.max(axis=0))
        radius = np.hypot(block[:, 0] - centre[0], block[:, 1] - centre[1]).max()
        px, py = centre[0] - self._a[:, 0], centre[1] - self._a[:, 1]
        t = np.clip((px * self._d[:, 0] + py * self._d[:, 1]) / self._len ** 2, 0.0, 1.0)
        distance = np.hypot(px - t * self._d[:, 0], py - t * self._d[:, 1])
        return np.flatnonzero(distance <= distance.min() + 2.0 * radius + NEAR_MARGIN)

    def point_at(self, s):
        """Point (x, y) at arc length s (clamped; wrapped on a closed line)."""
        s = s % self.length if self.closed else min(max(s, 0.0), self.length)
        i = int(np.clip(np.searchsorted(self._s, s, side='right') - 1, 0, len(self._len) - 1))
        t = (s - self._s[i]) / self._len[i]
        return (float(self._a[i, 0] + t * self._d[i, 0]),
                float(self._a[i, 1] + t * self._d[i, 1]))


def unwrap_progress(s, length):
    """
    Arc lengths of consecutive projections on a closed line of the given
    length, made continuous: the jump of a whole lap at the seam is removed.
    """
    s = np.asarray(s, dtype=float)
    if len(s) == 0:
        return s.copy()
    steps = np.diff(s)
    steps -= length * np.round(steps / length)
    return np.concatenate(([s[0]], s[0] + np.cumsum(steps)))


def wrap_angle(angle):
    """Angle in [-pi, pi]."""
    return math.remainder(angle, 2.0 * math.pi)


def to_frame(points, pose):
    """World points (N, 2) in the frame of pose (x, y, yaw)."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = points[:, 0] - x, points[:, 1] - y
    return np.column_stack((c * dx + s * dy, -s * dx + c * dy))


def from_frame(points, pose):
    """Points (N, 2) of the frame of pose (x, y, yaw) in the world."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack((x + c * points[:, 0] - s * points[:, 1],
                            y + s * points[:, 0] + c * points[:, 1]))


def offset_polyline(points, distance):
    """
    A polyline (N, 2) moved sideways by a distance [m]: to the left of its
    direction if the distance is positive, to the right if it is negative.
    Every point moves along the normal of the line there.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(points) < 2:
        raise ValueError('a polyline needs at least two points')
    tangent = np.gradient(points, axis=0)
    tangent /= np.maximum(np.hypot(tangent[:, 0], tangent[:, 1]), 1e-9)[:, None]
    return points + distance * np.column_stack((-tangent[:, 1], tangent[:, 0]))


def dash_pieces(points, dash, gap):
    """
    The pieces of a polyline (N, 2) that a dashed line draws: dash metres of
    it, then gap metres left out, and so on from its first point. The last
    piece ends where the line ends.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if dash <= 0.0 or gap < 0.0:
        raise ValueError('a dash must be longer than zero and a gap not negative')
    s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))))
    pieces, start = [], 0.0
    while start < s[-1]:
        end = min(start + dash, s[-1])
        stops = np.concatenate(([start], s[(s > start) & (s < end)], [end]))
        pieces.append(np.column_stack([np.interp(stops, s, points[:, i]) for i in (0, 1)]))
        start += dash + gap
    return pieces
