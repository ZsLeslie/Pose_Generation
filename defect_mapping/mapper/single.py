"""Map front polygons with OpenMVS depth or project directly into undistorted left and right images."""

import argparse
import json
import struct
import tempfile
from pathlib import Path

import cv2
import numpy as np
from matplotlib.path import Path as Polygon

from .annotations import read_annotation
from .colmap_io import read_exact, read_front_poses
from .paths import left_poses, parse_dataset_args
from .ply import load_laser, write_ply
from .side_camera import map_side_regions


def load_camera(model, image_name, image_size):
    poses, _ = read_front_poses(model, name_pattern="*")
    matches = [pose for pose in poses if Path(pose.name).name == image_name]
    if len(matches) != 1:
        raise ValueError(f"模型中找不到唯一对应的相机位姿：{image_name}")
    pose = matches[0]
    with (model / "cameras.bin").open("rb") as stream:
        count, = struct.unpack("<Q", read_exact(stream, 8))
        for _ in range(count):
            camera_id, kind, width, height = struct.unpack("<iiQQ", read_exact(stream, 24))
            if kind == 1:  # COLMAP PINHOLE
                fx, fy, cx, cy = struct.unpack("<4d", read_exact(stream, 32))
            elif kind == 0:  # SIMPLE_PINHOLE
                fx, cx, cy = struct.unpack("<3d", read_exact(stream, 24))
                fy = fx
            else:
                raise ValueError("请使用去畸变的 PINHOLE 或 SIMPLE_PINHOLE 相机模型。")
            if camera_id == pose.camera_id:
                if (width, height) != image_size:
                    raise ValueError(f"标注尺寸 {image_size} 与模型尺寸 {(width, height)} 不一致。")
                return pose, np.array([fx, fy]), np.array([cx, cy])
    raise ValueError(f"缺少相机 {pose.camera_id} 的内参。")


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
    camera = (points - pose.center) @ pose.camera_from_world[:3, :3].T
    ids = np.flatnonzero(camera[:, 2] > 0)
    z = camera[ids, 2]
    # COLMAP uses pixel centers at 0.5, while the annotation tool indexes from 0.
    xy = camera[ids, :2] / z[:, None] * focal + principal
    visible = ((xy >= 0) & (xy < image_size)).all(axis=1)
    return ids[visible], xy[visible], z[visible]


def map_regions(regions, depth, camera, image_size, laser, tolerance):
    pose, focal, principal = camera
    scale = np.array(image_size) / np.array(depth.shape[::-1])
    if not np.isclose(scale[0], scale[1], rtol=0.002):
        raise ValueError("深度图和标注图的宽高比不一致，请检查裁剪或缩放。")
    ids, xy, z = project_laser(laser, pose, focal, principal, image_size)
    pixels = np.floor(xy / scale).astype(int)
    measured = depth[pixels[:, 1], pixels[:, 0]]
    difference = np.abs(z - measured)
    consistent = (measured > 0) & (difference <= tolerance)

    # Back-project the annotated depth samples independently of laser coverage.
    rows, cols = np.nonzero(depth)
    centers = (np.column_stack([cols, rows]) + 0.5) * scale
    selected_pixels = np.zeros(len(rows), dtype=bool)
    selected_laser = np.zeros(len(ids), dtype=bool)
    results = []
    for region in regions:
        polygon = Polygon(region.points)
        inside = polygon.contains_points(xy - 0.5)
        matched = inside & consistent
        samples = polygon.contains_points(centers - 0.5)
        selected_pixels |= samples
        selected_laser |= matched
        results.append({
            "label": region.label,
            "depth_point_count": int(samples.sum()),
            "projected_laser_count": int(inside.sum()),
            "matched_laser_count": int(matched.sum()),
            "laser_vertex_indices_zero_based": ids[matched].tolist(),
            "median_abs_depth_difference_m": float(np.median(difference[matched])) if matched.any() else None,
        })
    depths = depth[rows[selected_pixels], cols[selected_pixels]]
    local_xy = (centers[selected_pixels] - principal) / focal * depths[:, None]
    local = np.column_stack([local_xy, depths])
    world = local @ pose.camera_from_world[:3, :3] + pose.center
    return ids[selected_laser], world, results


def run(args):
    reference, size, regions = read_annotation(args.annotation)
    if not regions:
        raise ValueError("请先在图片上标注至少一个缺陷。")
    corrected = args.pipeline / "laser_corrected" / "laser.ply"
    laser_path = args.laser or (corrected if corrected.is_file() else args.pipeline / "laser" / "laser.ply")
    output = args.output or args.pipeline.parent / "defects" / reference.stem
    if output.exists():
        raise FileExistsError(f"输出目录已存在，请用 --output 指定新目录：{output}")
    points, colors = load_laser(laser_path)
    if reference.name.lower().startswith(("left_", "right_")):
        right = reference.name.lower().startswith("right_")
        indices, results, details = map_side_regions(
            reference.name, size, regions, points,
            poses_path=args.right_poses if right else args.poses,
            intrinsics_path=args.right_intrinsics if right else args.left_intrinsics)
        world = np.empty((0, 3))
        print(f"{details['camera'].capitalize()} camera: {details['matched_front_image']} "
              f"({details['time_difference_ms']:g} ms), mirrored horizontal pixels, no occlusion filtering.")
    else:
        if not np.isfinite([args.depth_scale, args.tolerance]).all() or min(args.depth_scale, args.tolerance) <= 0:
            raise ValueError("深度缩放系数和允许的深度差必须是正数。")
        model = args.pipeline / "sparse_metric"
        depth_path = args.depth_dir / (reference.stem + ".png")
        camera = load_camera(model, reference.name, size)
        depth = load_depth(depth_path, args.depth_scale)
        indices, world, results = map_regions(regions, depth, camera, size, points, args.tolerance)
        details = {
            "camera": "front", "method": "depth_consistency", "model": str(model.resolve()),
            "depth": str(depth_path.resolve()), "depth_scale": args.depth_scale,
            "depth_size": depth.shape[::-1], "depth_tolerance_m": args.tolerance,
        }
    report = {
        "image": reference.name, "annotation": str(args.annotation.resolve()),
        "laser": str(laser_path.resolve()), "image_size": size, "laser_point_count": len(points),
        **details,
        "matched_laser_count": len(indices), "depth_point_count": len(world),
        "regions": results,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    # Publish the PLYs and their index report together, only after all writes succeed.
    with tempfile.TemporaryDirectory(dir=output.parent) as temporary:
        staged = Path(temporary) / "result"
        staged.mkdir()
        if len(world):
            write_ply(world, np.broadcast_to([0, 190, 255], world.shape), staged / "defect_depth.ply")
        if len(indices):
            colors[indices] = [255, 0, 0]
            write_ply(points, colors, staged / "laser_marked.ply")
            write_ply(points[indices], colors[indices], staged / "defect_laser.ply")
        (staged / "mapping.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        staged.rename(output)
    print(f"{len(world)} depth samples, {len(indices)} matched laser points. Output: {output}")
    if not len(indices):
        print("No laser points matched. Check camera alignment and laser coverage.")


def parse_args(argv=None, *, default_root=None, default_pipeline="pipeline"):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("annotation", type=Path, help="Single-image defect-regions-v1 JSON")
    parser.add_argument("--poses", type=Path, help="Rig poses for left_ images")
    parser.add_argument("--left-intrinsics", type=Path)
    parser.add_argument("--right-poses", type=Path, help="Rig poses for right_ images")
    parser.add_argument("--right-intrinsics", type=Path)
    parser.add_argument("--depth-dir", type=Path)
    parser.add_argument("--depth-scale", type=float, default=1000.0)
    parser.add_argument("--tolerance", type=float, default=0.10, help="Maximum camera Z difference in meters")
    args = parse_dataset_args(parser, argv, default_root, default_pipeline)
    root = args.data_root
    args.poses = args.poses or left_poses(root)
    args.right_poses = args.right_poses or root / "json/right/poses.json"
    args.left_intrinsics = args.left_intrinsics or root / "extrinsics/left_camera_intrinsic.yaml"
    args.right_intrinsics = args.right_intrinsics or root / "extrinsics/right_camera_intrinsic.yaml"
    args.depth_dir = args.depth_dir or root / "depth"
    return args


def main(**defaults):
    try:
        run(parse_args(**defaults))
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        raise SystemExit(f"ERROR: {error}") from error
