"""Project world-space laser points into raw left and right camera annotations."""

import json

import cv2
import numpy as np
from matplotlib.path import Path as Polygon

from .geometry import validate_transform
from .laser_ply import timestamp_from_name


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
        distortion = storage.getNode("distortion_coefficients").mat()
    finally:
        storage.release()
    if size != image_size:
        raise ValueError(f"标注尺寸 {image_size} 与侧相机标定尺寸 {size} 不一致。")
    if matrix is None or matrix.shape != (3, 3) or distortion is None:
        raise ValueError("侧相机标定文件缺少有效的相机矩阵或畸变参数。")
    return transform, matrix, distortion, frame["front_image_name"], delta_ms


def _project_regions(regions, laser, image_size, transform, matrix, distortion):
    camera = laser @ transform[:3, :3].T + transform[:3, 3]
    ids = np.flatnonzero(camera[:, 2] > 0)
    xy = np.empty((0, 2))
    if len(ids):
        # OpenCV uses the same zero-based pixel centers as annotate.py.
        projected, _ = cv2.projectPoints(camera[ids], np.zeros(3), np.zeros(3), matrix, distortion)
        xy = projected.reshape(-1, 2)
        # Both side cameras were calibrated on horizontally flipped images.
        # Return the distorted pixel to the original image used by annotate.py.
        xy[:, 0] = image_size[0] - 1 - xy[:, 0]
        in_frame = ((xy >= 0) & (xy < image_size)).all(axis=1)
        ids, xy = ids[in_frame], xy[in_frame]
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
    side = image_name.lower().partition("_")[0]
    if side not in ("left", "right"):
        raise ValueError(f"不是侧相机图像：{image_name}")
    transform, matrix, distortion, front_name, delta_ms = _load_camera(
        side, poses_path, intrinsics_path, image_name, image_size)
    indices, results = _project_regions(regions, laser, image_size, transform, matrix, distortion)
    details = {
        "camera": side, "method": "direct_projection", "horizontal_flip": True,
        "poses": str(poses_path.resolve()), "intrinsics": str(intrinsics_path.resolve()),
        "matched_front_image": front_name, "time_difference_ms": delta_ms,
        "depth": None, "depth_size": None, "depth_scale": None, "depth_tolerance_m": None,
    }
    return indices, results, details
