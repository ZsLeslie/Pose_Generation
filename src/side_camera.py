"""Project world-space laser points into undistorted left and right camera annotations."""

from pathlib import Path

import numpy as np

from . import SIDE_CAMERAS
from .calibration import load_side_intrinsics
from .distance_io import timestamp_from_name
from .file_io import read_json
from .geometry import validate_transform
from .projection import match_polygons


class SideCamera:
    """Read a side calibration and its timestamped rig poses once per batch."""

    def __init__(self, side, poses_path, intrinsics_path):
        if side not in SIDE_CAMERAS:
            raise ValueError(f"未知侧相机：{side}")
        self.side = side
        self.poses_path = Path(poses_path).resolve()
        self.intrinsics_path = Path(intrinsics_path).resolve()
        document = read_json(self.poses_path)
        if document["metadata"]["length_unit"] != "m":
            raise ValueError("侧相机位姿必须使用米制坐标。")
        self.frames = document["frames"]
        if not self.frames:
            raise ValueError("位姿文件中没有可用的相机帧。")
        self.times = [timestamp_from_name(f["front_image_name"]) for f in self.frames]
        self.size, self.matrix = load_side_intrinsics(self.intrinsics_path)

    def _match_pose(self, image_name):
        timestamp = timestamp_from_name(image_name)
        offsets = [round(abs(t - timestamp) * 1000, 3) for t in self.times]
        delta_ms = min(offsets)
        if delta_ms > 50 or offsets.count(delta_ms) != 1:
            raise ValueError(f"{image_name} 在 50 毫秒内没有唯一的最近位姿，最小时间差 {delta_ms} ms。")
        frame = self.frames[offsets.index(delta_ms)]
        transform = validate_transform(frame["poses"][self.side]["camera_from_world"],
                                       f"{self.side}.camera_from_world")
        return transform, frame["front_image_name"], delta_ms

    def project(self, image_name, image_size, laser, *, nearest_per_pixel=False):
        """Keep subpixels for polygon tests or the nearest positive Z per rounded pixel."""
        if not image_name.lower().startswith(f"{self.side}_"):
            raise ValueError(f"图像与 {self.side} 相机不匹配：{image_name}")
        if self.size != image_size:
            raise ValueError(f"标注尺寸 {image_size} 与侧相机标定尺寸 {self.size} 不一致。")
        transform, front_name, delta_ms = self._match_pose(image_name)
        matrix = self.matrix
        camera = laser @ transform[:3, :3].T + transform[:3, 3]
        ids = np.flatnonzero(camera[:, 2] > 0)
        xy = np.empty((0, 2))
        if len(ids):
            # Annotation images already use the pinhole model.
            front = camera[ids]
            xy = (front[:, :2] / front[:, 2:]) @ matrix[:2, :2].T + matrix[:2, 2]
            # Both cameras were calibrated on horizontally flipped images.
            xy[:, 0] = image_size[0] - 1 - xy[:, 0]
            if nearest_per_pixel:
                xy = np.floor(xy + 0.5)
            in_frame = ((xy >= 0) & (xy < image_size)).all(axis=1)
            ids, xy = ids[in_frame], xy[in_frame]
        if nearest_per_pixel:
            xy = xy.astype(np.int32)
            pixel = xy[:, 1] * image_size[0] + xy[:, 0]
            order = np.lexsort((camera[ids, 2], pixel))
            _, first = np.unique(pixel[order], return_index=True)
            keep = order[first]
            ids, xy = ids[keep], xy[keep]
        details = {
            "camera": self.side, "method": "direct_projection", "horizontal_flip": True,
            "projection_model": "pinhole",
            "poses": str(self.poses_path), "intrinsics": str(self.intrinsics_path),
            "matched_front_image": front_name, "time_difference_ms": delta_ms,
        }
        return ids, xy, details


def project_side_points(image_name, image_size, laser, *, poses_path, intrinsics_path,
                        nearest_per_pixel=False):
    """Single-image API. Use SideCamera directly when processing a batch."""
    side = image_name.lower().partition("_")[0]
    camera = SideCamera(side, poses_path, intrinsics_path)
    return camera.project(image_name, image_size, laser, nearest_per_pixel=nearest_per_pixel)


def match_side_regions(regions, ids, xy):
    """Select each projected vertex once, even when polygons overlap."""
    selected, _, results = match_polygons(regions, ids, xy)
    return selected, results


def map_side_regions(image_name, image_size, regions, laser, *, poses_path, intrinsics_path):
    """Return laser indices, per-region matches and projection metadata."""
    ids, xy, details = project_side_points(
        image_name, image_size, laser, poses_path=poses_path, intrinsics_path=intrinsics_path)
    indices, results = match_side_regions(regions, ids, xy)
    details.update(depth=None, depth_size=None, depth_scale=None, depth_tolerance_m=None)
    return indices, results, details
