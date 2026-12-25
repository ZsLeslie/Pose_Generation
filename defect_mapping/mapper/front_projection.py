"""Project defects onto rectified front images and undistort raw front annotations."""

import argparse
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

from .annotations import read_records
from .paths import add_front_options, parse_dataset_args
from .colmap_io import load_front_intrinsics, read_front_poses
from .overlays import contour_hits, draw_contour, draw_points
from .file_io import read_json, result_directory, write_json
from .ply import load_laser
from .front_camera import check_depth, load_depth, project_laser, project_raw, validate_depth_options


def load_frames(model, annotations):
    poses, _ = read_front_poses(model)
    by_name = {Path(p.name).name: p for p in poses}
    if len(by_name) != len(poses):
        raise ValueError("前相机模型中的图像文件名不唯一。")
    records = read_records(annotations)
    labels = {}
    for record in records:
        if not record["front"]:
            continue
        name = record["front_image_name"]
        if name not in by_name:
            raise ValueError(f"前图标注缺少对应位姿：{name}")
        labels.setdefault(name, []).extend(record["front"])
    return [(name, pose, labels.get(name, [])) for name, pose in by_name.items()]


def save_overlay(image, pixels, path):
    preview = image.copy()
    draw_points(preview, pixels)
    preview.save(path, quality=94, subsampling=0)


def render_frame(args, name, pose, defects, points, output, calibration, raw, *, intrinsics=load_front_intrinsics):
    with Image.open(args.images / name) as source:
        image = source.convert("RGB")
    focal, principal = intrinsics(args.model, pose.camera_id, image.size)
    if raw:
        ids, pixels, rays, z = project_raw(points, pose, image.size, calibration)
        xy = rays * focal + principal  # depth PNGs stay in COLMAP coordinates
    else:
        ids, xy, z = project_laser(points, pose, focal, principal, image.size)
        pixels = np.floor(xy).astype(np.int32)
    consistent = None
    if args.depth_dir:
        depth = load_depth(args.depth_dir / (Path(name).stem + ".png"), args.depth_scale)
        valid = ((xy >= 0) & (xy < image.size)).all(axis=1)
        consistent = np.zeros(len(ids), dtype=bool)
        consistent[valid], _, _ = check_depth(depth, image.size, xy[valid], z[valid], args.tolerance)

    def rectify(contour):
        if (calibration["image_width"], calibration["image_height"]) != image.size:
            raise ValueError(f"标定与图像尺寸不一致：{name}")
        target = np.diag([*focal, 1.0])
        target[:2, 2] = principal
        xy_rect = cv2.undistortPointsIter(
            contour.astype(float)[:, None], np.asarray(calibration["K"], float),
            np.asarray(calibration["D"], float), None, target,
            (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, 1e-7))
        return np.rint(xy_rect[:, 0]).astype(np.int32)

    inside_any = np.zeros(len(ids), dtype=bool)
    regions = []
    transform = rectify if not raw and calibration is not None else None
    for region, contour, inside, _ in contour_hits(defects, image.size, pixels, rectify=transform):
        inside_any |= inside
        region.update(contour=contour.tolist(), count=int(inside.sum()), vertex_indices=ids[inside].tolist())
        if consistent is not None:
            region["depth_count"] = int((inside & consistent).sum())
        regions.append(region)
        draw_contour(image, contour)

    save_overlay(image, pixels, output / "overlays" / name)
    coordinates = {"vertex_indices": ids.tolist(), "pixels_xy": pixels.tolist()}
    frame = {
        "image": name, "image_size": image.size, "camera_id": pose.camera_id,
        "focal_xy": focal.tolist(), "principal_xy": principal.tolist(),
        "in_frame_count": len(ids), "inside_annotation_count": int(inside_any.sum()),
        "regions": regions, "coordinates": f"points/{name}.json",
    }
    if consistent is not None:
        save_overlay(image, pixels[consistent], output / "depth_overlays" / name)
        coordinates["depth_vertex_indices"] = ids[consistent].tolist()
        frame["depth_count"] = int(consistent.sum())
        frame["depth_inside_annotation_count"] = int((inside_any & consistent).sum())
    write_json(output / frame["coordinates"], coordinates, indent=None, compact=True)
    return frame


def run(args):
    with result_directory(args.output) as staged:
        if args.depth_dir:
            validate_depth_options(args.depth_scale, args.tolerance)
        raw_path = getattr(args, "raw_calibration", None)
        annotation_path = getattr(args, "annotation_calibration", None)
        if raw_path and annotation_path:
            raise ValueError("原图模式直接使用原始标注，无需转换轮廓。")
        calib_path = raw_path or annotation_path
        calibration = read_json(calib_path) if calib_path else None
        points, _ = load_laser(args.laser)
        frames = load_frames(args.model, args.annotations)
        (staged / "overlays").mkdir()
        (staged / "points").mkdir()
        if args.depth_dir:
            (staged / "depth_overlays").mkdir()
        intrinsics = lru_cache(maxsize=None)(load_front_intrinsics)
        results = [render_frame(args, name, pose, defects, points, staged, calibration,
                                bool(raw_path), intrinsics=intrinsics)
                   for name, pose, defects in frames]
        regions = [r for frame in results for r in frame["regions"]]
        report = {
            "model": str(args.model.resolve()), "laser": str(args.laser.resolve()),
            "annotations": str(args.annotations.resolve()), "images": str(args.images.resolve()),
            "annotation_calibration": str(annotation_path.resolve()) if annotation_path else None,
            "image_space": "raw" if raw_path else "undistorted",
            "raw_calibration": str(raw_path.resolve()) if raw_path else None,
            "source_camera": getattr(args, "camera", None),
            "camera": "front", "horizontal_flip": False, "point_count": len(points),
            "frame_count": len(results), "annotated_frame_count": sum(bool(f["regions"]) for f in results),
            "region_count": len(regions), "hit_region_count": sum(r["count"] > 0 for r in regions),
            "frames": results,
        }
        if args.depth_dir:
            report.update(depth_dir=str(args.depth_dir.resolve()), depth_scale=args.depth_scale,
                          tolerance_m=args.tolerance,
                          depth_hit_region_count=sum(r["depth_count"] > 0 for r in regions))
        write_json(staged / "projection.json", report)
    print(f"{len(points)} vertices, {len(results)} front images, "
          f"{report['hit_region_count']}/{len(regions)} regions hit. Output: {args.output}")
    if args.depth_dir:
        print(f"Depth-consistent hits: {report['depth_hit_region_count']}/{len(regions)} regions.")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", "--source-camera", choices=("left", "right"), default="left",
                        help="Source of the world-space defect PLY. Target camera is always front.")
    parser.add_argument("--annotations", type=Path, help="Batch JSON with front_image_name and front contours")
    parser.add_argument("--images", type=Path, help="Front image directory (default: images_undistorted)")
    parser.add_argument("--raw-calibration", type=Path, help="Use original images and labels with this calibration")
    parser.add_argument("--undistorted", action="store_true", help="Labels are already rectified, skip conversion")
    parser.add_argument("--annotation-calibration", type=Path,
                        help="Original calibration for labels (default: calib_front.json next to the image directory)")
    add_front_options(parser)
    args = parse_dataset_args(parser, argv)
    root = args.data_root
    if args.raw_calibration and (args.undistorted or args.annotation_calibration):
        parser.error("--raw-calibration is only valid for original images")
    if args.images is None:
        if args.raw_calibration:
            args.images = root / "images" if (root / "images").is_dir() else root / "image"
        else:
            args.images = root / "images_undistorted"
    if not (args.raw_calibration or args.undistorted or args.annotation_calibration):
        args.annotation_calibration = args.images.parent / "calib_front.json"

    # Match task_<id>/images_undistorted to outputs/<id> without guessing among runs.
    base = root
    task = args.images.parent.name
    if task.startswith("task_") and task[5:].isdecimal():
        candidate = root / "outputs" / task[5:]
        if candidate.is_dir():
            base = candidate
    args.model = args.model or base / "pipeline/sparse_metric"
    args.annotations = args.annotations or root / "json/defect_infos_by_distance_labeled.json"
    if args.laser is None:
        args.laser = base / f"{args.camera}_defects/defect_laser.ply"
        legacy = base / "defects" / args.camera / "defect_laser.ply"
        if not args.laser.is_file() and legacy.is_file():
            args.laser = legacy

    if args.output is None:
        prefix = "" if args.camera == "left" else f"{args.camera}_"
        args.output = base / (prefix + ("front_projection_raw" if args.raw_calibration else "front_projection"))
    return args


def main():
    try:
        run(parse_args())
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        raise SystemExit(f"ERROR: {error}") from error
