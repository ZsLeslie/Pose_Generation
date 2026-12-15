"""Associate original laser indices with visible, annotated surface patches."""

from dataclasses import dataclass

import numpy as np
import open3d as o3d
from matplotlib.path import Path as Polygon

from .camera import View


@dataclass(frozen=True)
class Region:
    label: str
    view: View
    polygon: tuple[tuple[float, float], ...]
    tolerance_m: float

    def __post_init__(self):
        p = np.asarray(self.polygon, dtype=float)
        if (p.ndim != 2 or p.shape[1] != 2 or len(p) < 3 or not np.isfinite(p).all()
                or not self.label.strip() or not 0 < self.tolerance_m < np.inf):
            raise ValueError("请检查标注名称、多边形和距离容差。")
        x, y = p.T
        if abs(x @ np.roll(y, 1) - y @ np.roll(x, 1)) < 1e-12:
            raise ValueError("请绘制有面积的区域。")


@dataclass
class Match:
    region: Region
    indices: np.ndarray
    visible_count: int


class Mapper:
    def __init__(self, vertices, triangles, laser):
        self.scene = o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(o3d.core.Tensor(vertices, o3d.core.Dtype.Float32),
                                 o3d.core.Tensor(triangles, o3d.core.Dtype.UInt32))
        self.points = laser.astype(np.float32)
        result = self.scene.compute_closest_points(o3d.core.Tensor(self.points))
        self.surface = result["points"].numpy()
        self.distance = np.linalg.norm(self.surface - self.points, axis=1)

    def cast(self, eye, directions):
        rays = np.empty((*directions.shape[:-1], 6), dtype=np.float32)
        rays[..., :3] = eye
        rays[..., 3:] = directions
        return self.scene.cast_rays(o3d.core.Tensor.from_numpy(rays))

    def _visible(self, view, ids):
        if not len(ids):
            return ids
        # A ray through the closest surface point reaches that point at t=1.
        # Compare in meters so the tolerance stays fixed regardless of zoom or depth.
        directions = self.surface[ids] - np.asarray(view.eye, np.float32)
        hit = self.cast(view.eye, directions)["t_hit"].numpy()
        error = np.abs(hit - 1) * np.linalg.norm(directions, axis=1)
        in_front = (self.points[ids] - view.eye) @ view.basis()[2] > 0
        return ids[(error <= 0.001) & in_front]

    def match(self, region):
        polygon = np.asarray(region.polygon)
        bounds = (*polygon.min(axis=0), *polygon.max(axis=0))
        ids, uv, _ = region.view.project(self.surface, bounds)
        inside = Polygon(polygon).contains_points(uv)
        visible = self._visible(region.view, ids[inside])
        selected = visible[self.distance[visible] <= region.tolerance_m]
        return Match(region, selected, len(visible))

    def mask(self, matches):
        selected = np.zeros(len(self.points), dtype=bool)
        for match in matches:
            selected[match.indices] = True
        return selected
