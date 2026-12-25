"""Map front polygons with OpenMVS depth or project directly into undistorted left and right images."""

import argparse
import json
import tempfile
from pathlib import Path

import cv2
import numpy as np
from matplotlib.path import Path as Polygon

from .annotations import read_annotation
from .colmap_io import load_camera
from .front_camera import check_depth, load_depth, project_laser, validate_depth_options
from .paths import add_front_options, left_poses, parse_dataset_args
from .ply import load_laser, write_ply
from .side_camera import map_side_regions


def map_regions(regions, depth, camera, image_size, laser, tolerance):
    pose, focal, principal = camera
    ids, xy, z = project_laser(laser, pose, focal, principal, image_size)
    consistent, difference, scale = check_depth(depth, image_size, xy, z, tolerance)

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
    output = args.output or args.data_root / "defects" / reference.stem
    if output.exists():
        raise FileExistsError(f"输出目录已存在，请用 --output 指定新目录：{output}")
    points, colors = load_laser(args.laser)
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
        validate_depth_options(args.depth_scale, args.tolerance)
        model = args.model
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
        "laser": str(args.laser.resolve()), "image_size": size, "laser_point_count": len(points),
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


def parse_args(argv=None, *, default_root=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("annotation", type=Path, help="Single-image defect-regions-v1 JSON")
    parser.add_argument("--poses", type=Path, help="Rig poses for left_ images")
    parser.add_argument("--left-intrinsics", type=Path)
    parser.add_argument("--right-poses", type=Path, help="Rig poses for right_ images")
    parser.add_argument("--right-intrinsics", type=Path)
    add_front_options(parser)
    args = parse_dataset_args(parser, argv, default_root)
    root = args.data_root
    if args.laser is None:
        corrected = root / "pipeline/laser_corrected/laser.ply"
        args.laser = corrected if corrected.is_file() else root / "pipeline/laser/laser.ply"
    args.model = args.model or root / "pipeline/sparse_metric"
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
