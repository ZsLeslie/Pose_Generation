"""Project a world-space defect PLY onto original or rectified front images."""

import argparse
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

from src import PROJECT_ROOT, SIDE_CAMERAS
from src.annotations import read_records
from src.cli import add_depth_options, run_defect_command
from src.colmap_io import load_front_intrinsics, read_front_poses
from src.defect_overlays import contour_hits, draw_contour, draw_points
from src.file_io import read_json, result_directory, write_json
from src.pointcloud import load_laser
from src.projection import check_depth, load_depth, project_laser, project_raw, validate_depth_options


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
        xy_rect = cv2.undistortPoints(
            contour.astype(float)[:, None], np.asarray(calibration["K"], float),
            np.asarray(calibration["D"], float), P=target)
        return np.rint(xy_rect[:, 0]).astype(np.int32)

    inside_any = np.zeros(len(ids), dtype=bool)
    regions = []
    transform = rectify if not raw and calibration is not None else None
    for region, contour, inside, _ in contour_hits(defects, image.size, pixels, rectify=transform):
        inside_any |= inside
        region.update(count=int(inside.sum()), vertex_indices=ids[inside].tolist())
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
    base = PROJECT_ROOT / "outputs/456"
    parser.add_argument("--camera", "--source-camera", choices=SIDE_CAMERAS, default="left",
                        help="Source of the world-space defect PLY. Target camera is always front.")
    parser.add_argument("--laser", type=Path, help="Override the source camera's defect_laser.ply")
    parser.add_argument("--model", type=Path, default=base / "pipeline_cad/sparse_metric")
    parser.add_argument("--annotations", type=Path, default=PROJECT_ROOT / "json/defect_infos_by_distance_labeled.json")
    parser.add_argument("--images", type=Path, help="Front image directory (original images by default)")
    parser.add_argument("--output", type=Path, help="New output directory")
    parser.add_argument("--raw-calibration", type=Path, help="OpenCV K and D in calib_front.json")
    parser.add_argument("--undistorted", action="store_true", help="Use rectified images and pinhole projection")
    parser.add_argument("--annotation-calibration", type=Path,
                        help="Use calib_front.json only for polygons labeled on distorted images")
    add_depth_options(parser)
    args = parser.parse_args(argv)
    args.laser = args.laser or base / f"{args.camera}_defects/defect_laser.ply"
    task = Path("D:/Data/CarData/task_456")
    rectified = args.undistorted or args.annotation_calibration is not None
    if args.images is None:
        original = task / "images" if (task / "images").is_dir() else task / "image"
        args.images = task / "images_undistorted" if rectified else original
    if rectified and args.raw_calibration:
        parser.error("--raw-calibration is only valid for original images")
    if not rectified and not args.raw_calibration:
        args.raw_calibration = args.images.parent / "calib_front.json"
    if args.output is None:
        prefix = "" if args.camera == "left" else f"{args.camera}_"
        args.output = base / (prefix + ("front_projection" if rectified else "front_projection_raw"))
    return args


def main():
    run_defect_command(run, parse_args())


if __name__ == "__main__":
    main()
