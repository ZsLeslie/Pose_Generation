"""Project world-space laser points into undistorted left and right camera annotations."""

import json
import math
import re
from pathlib import PurePosixPath

import cv2
import numpy as np
from matplotlib.path import Path as Polygon

from .geometry import validate_transform


def timestamp_seconds(value):
    """Accept epoch seconds, milliseconds, microseconds or nanoseconds."""
    value = float(value)
    if not math.isfinite(value) or value < 0:
        raise ValueError("Timestamp must be finite and nonnegative")
    for threshold, divisor in ((1e17, 1e9), (1e14, 1e6), (1e11, 1e3)):
        if value >= threshold:
            return value / divisor
    return value


def timestamp_from_name(name):
    stem = PurePosixPath(name.replace("\\", "/")).stem
    tokens = re.findall(r"\d+(?:\.\d+)?", stem)
    if not tokens or len(tokens[-1].split(".")[0]) < 10:
        raise ValueError(f"No capture timestamp in {name}")
    return timestamp_seconds(tokens[-1])


def _load_camera(side, poses_path, intrinsics_path, image_name, image_size):
    document = json.loads(poses_path.read_text(encoding="utf-8-sig"))
    if document["metadata"]["length_unit"] != "m":
        raise ValueError("侧相机位姿必须使用米制坐标。")
    frames = document["frames"]
    if not frames:
        raise ValueError("位姿文件中没有可用的相机帧。")
    timestamp = timestamp_from_name(image_name)
    offsets = [round(abs(timestamp_from_name(f["front_image_name"]) - timestamp) * 1000, 3)
               for f in frames]
    delta_ms = min(offsets)
    if delta_ms > 50 or offsets.count(delta_ms) != 1:
        raise ValueError(f"{image_name} 在 50 毫秒内没有唯一的最近位姿，最小时间差 {delta_ms} ms。")
    frame = frames[offsets.index(delta_ms)]
    transform = validate_transform(frame["poses"][side]["camera_from_world"], f"{side}.camera_from_world")

    if not intrinsics_path.is_file():
        raise FileNotFoundError(intrinsics_path)
    storage = cv2.FileStorage(str(intrinsics_path), cv2.FILE_STORAGE_READ)
    try:
        size = tuple(int(storage.getNode(key).real()) for key in ("image_width", "image_height"))
        matrix = storage.getNode("camera_matrix").mat()
    finally:
        storage.release()
    if size != image_size:
        raise ValueError(f"标注尺寸 {image_size} 与侧相机标定尺寸 {size} 不一致。")
    if matrix is None or matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError("侧相机标定文件缺少有效的相机矩阵。")
    return transform, matrix, frame["front_image_name"], delta_ms


def project_side_points(image_name, image_size, laser, *, poses_path, intrinsics_path,
                        nearest_per_pixel=False):
    """Return vertex IDs, image coordinates and pose metadata.

    In pixel mode, round to pixel centers and keep the smallest positive camera Z
    at each pixel. The default preserves subpixel coordinates for polygon tests.
    """
    side = image_name.lower().partition("_")[0]
    if side not in ("left", "right"):
        raise ValueError(f"不是侧相机图像：{image_name}")
    transform, matrix, front_name, delta_ms = _load_camera(
        side, poses_path, intrinsics_path, image_name, image_size)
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
        "camera": side, "method": "direct_projection", "horizontal_flip": True,
        "projection_model": "pinhole",
        "poses": str(poses_path.resolve()), "intrinsics": str(intrinsics_path.resolve()),
        "matched_front_image": front_name, "time_difference_ms": delta_ms,
    }
    return ids, xy, details


def match_side_regions(regions, ids, xy):
    """Select each projected vertex once, even when polygons overlap."""
    selected = np.zeros(len(ids), dtype=bool)
    results = []
    for region in regions:
        inside = Polygon(region.points).contains_points(xy)
        selected |= inside
        results.append({
            "label": region.label, "depth_point_count": 0,
            "projected_laser_count": int(inside.sum()), "matched_laser_count": int(inside.sum()),
            "laser_vertex_indices_zero_based": ids[inside].tolist(),
            "median_abs_depth_difference_m": None,
        })
    return ids[selected], results


def map_side_regions(image_name, image_size, regions, laser, *, poses_path, intrinsics_path):
    """Return laser indices, per-region matches and projection metadata."""
    ids, xy, details = project_side_points(
        image_name, image_size, laser, poses_path=poses_path, intrinsics_path=intrinsics_path)
    indices, results = match_side_regions(regions, ids, xy)
    details.update(depth=None, depth_size=None, depth_scale=None, depth_tolerance_m=None)
    return indices, results, details
