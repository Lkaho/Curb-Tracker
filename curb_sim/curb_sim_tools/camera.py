"""
Pinhole camera mounted on the vehicle: projection of points given in base_link
onto the images of the chase camera, for drawing on them.

The camera body frame is that of Gazebo: x along the optical axis, y to the
left, z up; the image has u to the right and v down.
"""

import numpy as np

#: Points closer to the camera than this along its axis are not drawn [m].
NEAR = 0.3


class Camera:
    """
    width, height: image size [pixels]; fx, fy, cx, cy: pinhole intrinsics;
    position: of the camera in base_link [m]; quaternion_xyzw: orientation of
    the camera body in base_link.
    """

    def __init__(self, width, height, fx, fy, cx, cy, position, quaternion_xyzw):
        self.width, self.height = int(width), int(height)
        self.fx, self.fy, self.cx, self.cy = float(fx), float(fy), float(cx), float(cy)
        self.position = np.asarray(position, dtype=float)
        x, y, z, w = (float(v) for v in quaternion_xyzw)
        # Columns: the camera axes in base_link.
        self.rotation = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    @classmethod
    def load(cls, path):
        """Camera of a camera.yaml written by scripts/record_frames.py."""
        import yaml

        with open(path, encoding='utf-8') as stream:
            g = yaml.safe_load(stream)
        return cls(g['width'], g['height'], g['fx'], g['fy'], g['cx'], g['cy'], g['position'],
                   g['quaternion_xyzw'])

    def to_camera(self, points):
        """Points (N, 3) of base_link in the camera body frame."""
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        return (points - self.position) @ self.rotation

    def pixels(self, camera_points):
        """Pixels (N, 2) of points in the camera body frame (in front of it)."""
        p = np.asarray(camera_points, dtype=float).reshape(-1, 3)
        return np.column_stack((self.cx - self.fx * p[:, 1] / p[:, 0],
                                self.cy - self.fy * p[:, 2] / p[:, 0]))

    def project(self, points):
        """
        Pixels (N, 2) of points (N, 3) of base_link, and a mask of the points in
        front of the camera (the pixels of the others are meaningless).
        """
        p = self.to_camera(points)
        front = p[:, 0] > NEAR
        safe = np.where(front[:, None], p, [1.0, 0.0, 0.0])
        return self.pixels(safe), front

    def project_polyline(self, points):
        """
        Pixel polylines of a polyline (N, 3) of base_link: the parts in front
        of the camera, cut at the near plane. Returns a list of (M, 2) arrays.
        """
        p = self.to_camera(points)
        pieces, current = [], []
        for a, b in zip(p[:-1], p[1:]):
            a_in, b_in = a[0] > NEAR, b[0] > NEAR
            if a_in and not current:
                current.append(a)
            if a_in != b_in:
                cut = a + (NEAR - a[0]) / (b[0] - a[0]) * (b - a)
                cut[0] = NEAR
                if a_in:
                    current.append(cut)
                    pieces.append(current)
                    current = []
                else:
                    current = [cut, b]
            elif b_in:
                current.append(b)
        if len(current) > 1:
            pieces.append(current)
        return [self.pixels(np.array(piece)) for piece in pieces if len(piece) > 1]


def on_ground(points_xy, z):
    """(N, 3) points from (N, 2) points at a constant height z."""
    points_xy = np.asarray(points_xy, dtype=float).reshape(-1, 2)
    return np.column_stack((points_xy, np.full(len(points_xy), float(z))))


def box_corners(x0, x1, y0, y1, z0, z1):
    """The eight corners (8, 3) of an axis-aligned box."""
    return np.array([(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)],
                    dtype=float)
