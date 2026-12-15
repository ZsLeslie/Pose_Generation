"""Pinhole view in the project's X-right, Y-down, Z-forward world."""

from dataclasses import dataclass, replace

import numpy as np


@dataclass(frozen=True)
class View:
    eye: tuple[float, float, float]
    yaw: float = -90.0
    pitch: float = 0.0
    fov: float = 79.0

    def __post_init__(self):
        if (len(self.eye) != 3 or not np.isfinite([*self.eye, self.yaw, self.pitch, self.fov]).all()
                or not 5 <= self.fov <= 140 or abs(self.pitch) > 90):
            raise ValueError("相机参数无效。")

    def basis(self):
        yaw, pitch = np.radians([self.yaw, self.pitch])
        right = [np.cos(yaw), 0, -np.sin(yaw)]
        forward = [np.sin(yaw) * np.cos(pitch), -np.sin(pitch), np.cos(yaw) * np.cos(pitch)]
        return np.array([right, np.cross(forward, right), forward], dtype=np.float32)

    def moved(self, dx, dy, dz):
        delta = np.array([dx, dy, dz]) @ self.basis()
        return replace(self, eye=tuple(np.asarray(self.eye) + delta))

    def focal(self, height):
        return height / (2 * np.tan(np.radians(self.fov) / 2))

    def to_plane(self, xy, size):
        # Store annotation coordinates at unit camera depth, independent of window size.
        return (np.asarray(xy) - np.asarray(size) / 2) / self.focal(size[1])

    def to_screen(self, uv, size):
        return np.asarray(uv) * self.focal(size[1]) + np.asarray(size) / 2

    def project(self, points, bounds):
        """Return original indices, unit-plane positions and Z within an image rectangle."""
        x0, y0, x1, y1 = bounds
        local = (points - np.asarray(self.eye, np.float32)) @ self.basis().T
        x, y, z = local.T
        keep = ((z > 0.001) & (x >= x0 * z) & (x <= x1 * z)
                & (y >= y0 * z) & (y <= y1 * z))
        ids = np.flatnonzero(keep)
        return ids, local[ids, :2] / z[ids, None], z[ids]


def section_view(vertices, z, yaw=-90.0):
    """Start near the middle of the local cross section of the elongated task 456 mesh."""
    section = vertices[np.abs(vertices[:, 2] - z) <= 0.4, :2]
    if not len(section):
        section = vertices[:, :2]
    x, y = (section.min(axis=0) + section.max(axis=0)) / 2
    return View((float(x), float(y), float(z)), yaw)
