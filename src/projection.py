"""Front-camera projection, depth consistency and subpixel polygon matching."""

import cv2
import numpy as np
from matplotlib.path import Path as Polygon


def validate_depth_options(scale, tolerance):
    if not np.isfinite([scale, tolerance]).all() or min(scale, tolerance) <= 0:
        raise ValueError("深度缩放系数和允许的深度差必须为正数。")


def _camera_points(points, pose):
    camera = (points - pose.center) @ pose.camera_from_world[:3, :3].T
    return camera, np.flatnonzero(camera[:, 2] > 0)


def load_depth(path, scale):
    raw = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if raw is None or raw.ndim != 2 or raw.dtype != np.uint16:
        raise ValueError(f"需要单通道 16 位深度图：{path}")
    depth = raw.astype(np.float64) / scale
    # Reject isolated depth spikes. Keep the actual measurement at each accepted pixel.
    padded = np.pad(depth, 1)
    height, width = depth.shape
    support = np.zeros_like(raw, dtype=np.uint8)
    for dy in range(3):
        for dx in range(3):
            neighbor = padded[dy:dy + height, dx:dx + width]
            support += (neighbor > 0) & (np.abs(neighbor - depth) <= 0.10)
    depth[support < 3] = 0  # self and at least two consistent neighbors
    return depth


def project_laser(points, pose, focal, principal, image_size):
    camera, ids = _camera_points(points, pose)
    z = camera[ids, 2]
    # COLMAP uses pixel centers at 0.5, while the annotation tool indexes from 0.
    xy = camera[ids, :2] / z[:, None] * focal + principal
    visible = ((xy >= 0) & (xy < image_size)).all(axis=1)
    return ids[visible], xy[visible], z[visible]


def project_raw(points, pose, size, calibration):
    """Return raw pixel indices and the corresponding normalized camera rays."""
    if (calibration["image_width"], calibration["image_height"]) != size:
        raise ValueError(f"前相机标定与原图尺寸不一致：{pose.name}")
    k = np.asarray(calibration["K"], float)
    d = np.asarray(calibration["D"], float)
    camera, ids = _camera_points(points, pose)
    if not len(ids):
        return ids, np.empty((0, 2), np.int32), np.empty((0, 2)), np.empty(0)

    # Test visibility after distortion. Some raw pixels lie outside the rectified view.
    uv, _ = cv2.projectPoints(camera[ids], np.zeros(3), np.zeros(3), k, d)
    uv = uv[:, 0]
    pixels = np.floor(uv + .5)
    inside = ((pixels >= 0) & (pixels < size)).all(axis=1)
    ids, pixels = ids[inside], pixels[inside].astype(np.int32)
    rays = camera[ids, :2] / camera[ids, 2:]
    if len(ids):
        # Far off-axis rays can fold back into the image under a polynomial lens model.
        inverse = cv2.undistortPointsIter(
            uv[inside, None], k, d, None, None,
            (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, 1e-7))
        valid = np.linalg.norm(inverse[:, 0] - rays, axis=1) < 1e-5
        ids, pixels, rays = ids[valid], pixels[valid], rays[valid]
    return ids, pixels, rays, camera[ids, 2]


def check_depth(depth, image_size, xy, z, tolerance):
    """Compare camera Z with depth samples at COLMAP pixel coordinates."""
    scale = np.array(image_size) / np.array(depth.shape[::-1])
    if not np.isclose(scale[0], scale[1], rtol=0.002):
        raise ValueError("深度图和标注图的宽高比不一致，请检查裁剪或缩放。")
    pixels = np.floor(xy / scale).astype(int)
    measured = depth[pixels[:, 1], pixels[:, 0]]
    difference = np.abs(z - measured)
    consistent = (measured > 0) & (difference <= tolerance)
    return consistent, difference, scale


def match_polygons(regions, ids, xy, *, depth_xy=None, consistent=None, difference=None):
    """Match manual polygons in image coordinates. A vertex can belong to several regions."""
    selected = np.zeros(len(ids), dtype=bool)
    selected_pixels = np.zeros(len(depth_xy) if depth_xy is not None else 0, dtype=bool)
    results = []
    for region in regions:
        polygon = Polygon(region.points)
        inside = polygon.contains_points(xy)
        matched = inside if consistent is None else inside & consistent
        selected |= matched
        depth_count = 0
        if depth_xy is not None:
            samples = polygon.contains_points(depth_xy)
            selected_pixels |= samples
            depth_count = int(samples.sum())
        median = None
        if difference is not None and matched.any():
            median = float(np.median(difference[matched]))
        results.append({
            "label": region.label, "depth_point_count": depth_count,
            "projected_laser_count": int(inside.sum()), "matched_laser_count": int(matched.sum()),
            "laser_vertex_indices_zero_based": ids[matched].tolist(),
            "median_abs_depth_difference_m": median,
        })
    return ids[selected], selected_pixels, results


def map_regions(regions, depth, camera, image_size, laser, tolerance):
    pose, focal, principal = camera
    ids, xy, z = project_laser(laser, pose, focal, principal, image_size)
    consistent, difference, scale = check_depth(depth, image_size, xy, z, tolerance)

    # Back-project the annotated depth samples independently of laser coverage.
    rows, cols = np.nonzero(depth)
    centers = (np.column_stack([cols, rows]) + 0.5) * scale
    selected, selected_pixels, results = match_polygons(
        regions, ids, xy - 0.5, depth_xy=centers - 0.5, consistent=consistent, difference=difference)
    depths = depth[rows[selected_pixels], cols[selected_pixels]]
    local_xy = (centers[selected_pixels] - principal) / focal * depths[:, None]
    local = np.column_stack([local_xy, depths])
    world = local @ pose.camera_from_world[:3, :3] + pose.center
    return selected, world, results
