"""Project a world-space defect PLY onto original or rectified front images."""

import argparse
import json
import tempfile
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw

from map_defects import check_depth, load_depth, load_front_intrinsics, load_laser, project_laser
from map_left_defects import read_contour
from src import PROJECT_ROOT
from src.colmap_io import read_front_poses


def load_frames(model, annotations):
    poses, _ = read_front_poses(model)
    by_name = {Path(p.name).name: p for p in poses}
    if len(by_name) != len(poses):
        raise ValueError("前相机模型中的图像文件名不唯一。")
    records = json.loads(annotations.read_text(encoding="utf-8-sig"))
    if not isinstance(records, list):
        raise ValueError("标注文件应为按距离排列的记录列表。")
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
    draw = ImageDraw.Draw(preview)
    for x, y in pixels.tolist():
        draw.ellipse((x - 3, y - 3, x + 3, y + 3), fill="#ff3030", outline="black")
    preview.save(path, quality=94, subsampling=0)


def project_raw(points, pose, size, calibration):
    """Return raw pixel indices and the corresponding normalized camera rays."""
    if (calibration["image_width"], calibration["image_height"]) != size:
        raise ValueError(f"前相机标定与原图尺寸不一致：{pose.name}")
    k = np.asarray(calibration["K"], float)
    d = np.asarray(calibration["D"], float)
    camera = (points - pose.center) @ pose.camera_from_world[:3, :3].T
    ids = np.flatnonzero(camera[:, 2] > 0)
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


def render_frame(args, name, pose, defects, points, output, calibration, raw):
    with Image.open(args.images / name) as source:
        image = source.convert("RGB")
    focal, principal = load_front_intrinsics(args.model, pose.camera_id, image.size)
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

    mask = np.zeros(image.size[::-1], np.uint8)
    inside_any = np.zeros(len(ids), dtype=bool)
    regions = []
    draw = ImageDraw.Draw(image)
    for defect in defects:
        contour = read_contour(defect, image.size)
        if not raw and calibration is not None:
            if (calibration["image_width"], calibration["image_height"]) != image.size:
                raise ValueError(f"标定与图像尺寸不一致：{name}")
            # Only the annotation vertices are distorted. The target is already rectified.
            target = np.diag([*focal, 1.0])
            target[:2, 2] = principal
            xy_rect = cv2.undistortPoints(
                contour.astype(float)[:, None], np.asarray(calibration["K"], float),
                np.asarray(calibration["D"], float), P=target)
            contour = np.rint(xy_rect[:, 0]).astype(np.int32)
        mask.fill(0)
        cv2.fillPoly(mask, [contour], 1)
        inside = mask[pixels[:, 1], pixels[:, 0]].astype(bool)
        inside_any |= inside
        region = {
            "uuid": defect["uuid"], "fault_type": defect["fault_type"], "score": defect["score"],
            "count": int(inside.sum()), "vertex_indices": ids[inside].tolist(),
        }
        if consistent is not None:
            region["depth_count"] = int((inside & consistent).sum())
        regions.append(region)
        draw.polygon(contour.ravel().tolist(), outline="#00ff99", width=4)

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
    (output / frame["coordinates"]).write_text(
        json.dumps(coordinates, separators=(",", ":")) + "\n", encoding="utf-8")
    return frame


def run(args):
    if args.output.exists():
        raise FileExistsError(f"请用 --output 指定新的输出目录：{args.output}")
    if args.depth_dir and (not np.isfinite([args.depth_scale, args.tolerance]).all()
                           or min(args.depth_scale, args.tolerance) <= 0):
        raise ValueError("深度缩放系数和允许的深度差必须为正数。")
    raw_path = getattr(args, "raw_calibration", None)
    annotation_path = getattr(args, "annotation_calibration", None)
    if raw_path and annotation_path:
        raise ValueError("原图模式直接使用原始标注，无需转换轮廓。")
    calib_path = raw_path or annotation_path
    calibration = json.loads(calib_path.read_text(encoding="utf-8-sig")) if calib_path else None
    points, _ = load_laser(args.laser)
    frames = load_frames(args.model, args.annotations)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as temporary:
        staged = Path(temporary) / "result"
        staged.mkdir()
        (staged / "overlays").mkdir()
        (staged / "points").mkdir()
        if args.depth_dir:
            (staged / "depth_overlays").mkdir()
        results = [render_frame(args, name, pose, defects, points, staged, calibration, bool(raw_path))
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
        (staged / "projection.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        staged.rename(args.output)
    print(f"{len(points)} vertices, {len(results)} front images, "
          f"{report['hit_region_count']}/{len(regions)} regions hit. Output: {args.output}")
    if args.depth_dir:
        print(f"Depth-consistent hits: {report['depth_hit_region_count']}/{len(regions)} regions.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    base = PROJECT_ROOT / "outputs/456"
    parser.add_argument("--laser", type=Path, default=base / "left_defects/defect_laser.ply")
    parser.add_argument("--model", type=Path, default=base / "pipeline_cad/sparse_metric")
    parser.add_argument("--annotations", type=Path, default=PROJECT_ROOT / "json/defect_infos_by_distance_labeled.json")
    parser.add_argument("--images", type=Path, help="Front image directory (original images by default)")
    parser.add_argument("--output", type=Path, help="New output directory")
    parser.add_argument("--raw-calibration", type=Path, help="OpenCV K and D in calib_front.json")
    parser.add_argument("--undistorted", action="store_true", help="Use rectified images and pinhole projection")
    parser.add_argument("--annotation-calibration", type=Path,
                        help="Use calib_front.json only for polygons labeled on distorted images")
    parser.add_argument("--depth-dir", type=Path, help="Also render depth-consistent points using front depth PNGs")
    parser.add_argument("--depth-scale", type=float, default=1000.0)
    parser.add_argument("--tolerance", type=float, default=0.10, help="Maximum camera Z difference in meters")
    args = parser.parse_args()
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
        args.output = base / ("front_projection" if rectified else "front_projection_raw")
    try:
        run(args)
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        parser.exit(2, f"ERROR: {error}\n")


if __name__ == "__main__":
    main()
