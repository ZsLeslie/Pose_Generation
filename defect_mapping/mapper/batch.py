"""Map left, right or front camera defect contours to a stitched laser PLY."""

import argparse
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

from .annotations import batch_image_name, read_batch
from .colmap_io import front_poses_by_name, load_front_intrinsics
from .file_io import read_json, result_directory, write_json
from .front_camera import check_depth, contour_rectifier, load_depth, project_laser, validate_depth_options
from .geometry import nearest_pixel_indices
from .overlays import contour_hits, draw_contour, draw_points
from .paths import (add_camera_args, add_front_options, parse_dataset_args,
                    resolve_front_paths, resolve_side_paths)
from .ply import load_laser, write_ply
from .side_camera import project_side_points


def front_projector(args):
    """Load the metric poses and original lens calibration once per batch."""
    if args.depth_dir:
        validate_depth_options(args.depth_scale, args.tolerance)
    poses = front_poses_by_name(args.model)
    calibration = read_json(args.annotation_calibration) if args.annotation_calibration else None
    intrinsics = lru_cache(maxsize=None)(load_front_intrinsics)

    def project(name, size, points):
        if name not in poses:
            raise ValueError(f"前图标注缺少对应位姿：{name}")
        pose = poses[name]
        focal, principal = intrinsics(args.model, pose.camera_id, size)
        rectify = contour_rectifier(calibration, focal, principal, size)
        ids, xy, z = project_laser(points, pose, focal, principal, size)
        details = {"camera_id": pose.camera_id, "focal_xy": focal.tolist(),
                   "principal_xy": principal.tolist(), "in_frame_count": len(ids)}
        if args.depth_dir:
            depth = load_depth(args.depth_dir / Path(name).with_suffix(".png"), args.depth_scale)
            valid, _, _ = check_depth(depth, size, xy, z, args.tolerance)
            ids, xy, z = ids[valid], xy[valid], z[valid]
            details["depth_count"] = len(ids)
        pixels = np.floor(xy).astype(np.int32)
        keep = nearest_pixel_indices(pixels, z, size[0])
        return ids[keep], pixels[keep], details, rectify

    return project


def map_frame(record, points, selected, args, overlays, project_front):
    name = batch_image_name(record, args.camera)
    with Image.open(args.images / name) as source:
        size = source.size
        preview = source.convert("RGB") if overlays else None
    if project_front is not None:
        ids, pixels, details, rectify = project_front(name, size, points)
    else:
        ids, pixels, pose = project_side_points(
            name, size, points, poses_path=args.poses, intrinsics_path=args.intrinsics,
            nearest_per_pixel=True)
        details = {"matched_front_image": pose["matched_front_image"],
                   "time_difference_ms": pose["time_difference_ms"]}
        rectify = None
    matched = np.zeros(len(ids), dtype=bool)
    regions = []
    for region, contour, inside, area in contour_hits(record[args.camera], size, pixels, rectify=rectify):
        matched |= inside
        if project_front is not None:
            region["contour"] = contour.tolist()
        regions.append({
            **region, "mask_pixel_count": area,
            "matched_laser_count": int(inside.sum()),
            "laser_vertex_indices_zero_based": ids[inside].tolist(),
            "pixels_xy": pixels[inside].tolist(),
        })
        if preview is not None:
            draw_contour(preview, contour)
    # Preserve all region memberships but write each original vertex only once.
    selected[ids[matched]] = True
    if preview is not None:
        draw_points(preview, pixels[matched])
        preview.save(overlays / name, quality=92)
    return {
        "image": name, "image_size": size, "distance": record.get("distance"), **details,
        "projected_pixel_count": len(ids), "matched_laser_count": int(matched.sum()),
        "regions": regions,
    }


def run(args):
    with result_directory(args.output) as staged:
        annotated = read_batch(args.annotations, args.camera)
        front = args.camera == "front"
        project_front = front_projector(args) if front else None
        points, colors = load_laser(args.laser)
        selected = np.zeros(len(points), dtype=bool)
        overlays = staged / "overlays" if args.overlays else None
        if overlays:
            overlays.mkdir()
        frames = [map_frame(record, points, selected, args, overlays, project_front) for record in annotated]
        regions = [region for frame in frames for region in frame["regions"]]
        hits = sum(region["matched_laser_count"] > 0 for region in regions)
        count = int(selected.sum())
        report = {
            "annotations": str(args.annotations.resolve()), "images": str(args.images.resolve()),
            "laser": str(args.laser.resolve()), "camera": args.camera,
            "projection_model": "pinhole", "horizontal_flip": not front,
            "visibility": "nearest_positive_camera_z_per_pixel",
            "laser_point_count": len(points), "matched_laser_count": count,
            "frame_count": len(frames), "region_count": len(regions),
            "matched_region_count": hits, "frames": frames,
        }
        if front:
            path = args.annotation_calibration
            report.update(model=str(args.model.resolve()), image_space="undistorted",
                          annotation_calibration=str(path.resolve()) if path else None)
            if args.depth_dir:
                report.update(depth_dir=str(args.depth_dir.resolve()), depth_scale=args.depth_scale,
                              tolerance_m=args.tolerance)
        else:
            report.update(poses=str(args.poses.resolve()), intrinsics=str(args.intrinsics.resolve()))
        write_json(staged / "mapping.json", report, indent=None)
        if count:
            colors[selected] = [255, 0, 0]
            write_ply(points[selected], colors[selected], staged / "defect_laser.ply")
            write_ply(points, colors, staged / "laser_marked.ply")
    print(f"{len(frames)} {args.camera} images, {hits}/{len(regions)} regions matched, "
          f"{count}/{len(points)} unique laser points. Output: {args.output}")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    add_camera_args(parser, ("left", "right", "front"))
    parser.add_argument("--annotations", type=Path, help="Batch JSON with per-camera contour lists")
    parser.add_argument("--overlays", action="store_true", help="Draw contours and matching pixels on images")
    add_front_options(parser.add_argument_group("Front camera"))
    args = parse_dataset_args(parser, argv)
    if args.camera == "front":
        if args.poses or args.intrinsics:
            parser.error("前相机从 --model 读取位姿和内参，不能使用 --poses 或 --intrinsics。")
        if args.undistorted and args.annotation_calibration:
            parser.error("已去畸变的标注不能同时指定 --annotation-calibration。")
        base = resolve_front_paths(args)
    else:
        if args.model or args.depth_dir or args.annotation_calibration or args.undistorted:
            parser.error("模型、深度图和标注去畸变选项仅适用于 --camera front。")
        resolve_side_paths(args)
        base = args.data_root
        args.annotations = args.annotations or base / "json/defect_infos_by_distance.json"
    args.laser = args.laser or base / "pipeline/laser/laser.ply"
    args.output = args.output or base / f"{args.camera}_defects"
    return args


def main():
    try:
        run(parse_args())
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        raise SystemExit(f"ERROR: {error}") from error
