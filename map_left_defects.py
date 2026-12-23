"""Map left camera contours in defect_infos_by_distance.json to a stitched laser PLY."""

import argparse
import json
import tempfile
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw

from map_defects import load_laser
from src import PROJECT_ROOT
from src.annotations import valid_polygon
from src.pointcloud import write_ply
from src.side_camera import project_side_points


def read_contour(defect, size):
    # Exported polygons may end on the outer image edge (e.g. y == height).
    points = np.asarray(defect["size"]["contour"])
    if (points.ndim != 2 or points.shape[1] != 2 or points.dtype.kind not in "iu"
            or (points < 0).any() or (points > size).any()
            or not valid_polygon(tuple(map(tuple, points.tolist())))):
        raise ValueError(f"左图缺陷轮廓无效：{defect['uuid']}")
    return points.astype(np.int32)


def map_frame(record, points, selected, args, overlays):
    name = record["left_image_name"]
    if not isinstance(name, str) or Path(name).name != name or not name.lower().startswith("left_"):
        raise ValueError(f"左图文件名无效：{name}")
    with Image.open(args.images / name) as source:
        size = source.size
        preview = source.convert("RGB") if overlays else None
    ids, pixels, details = project_side_points(
        name, size, points, poses_path=args.poses, intrinsics_path=args.left_intrinsics,
        nearest_per_pixel=True)
    mask = np.zeros(size[::-1], dtype=np.uint8)
    matched = np.zeros(len(ids), dtype=bool)
    regions = []
    for defect in record["left"]:
        contour = read_contour(defect, size)
        mask.fill(0)
        cv2.fillPoly(mask, [contour], 1)
        inside = mask[pixels[:, 1], pixels[:, 0]].astype(bool)
        matched |= inside
        regions.append({
            "uuid": defect["uuid"], "fault_type": defect["fault_type"], "score": defect["score"],
            "mask_pixel_count": cv2.countNonZero(mask),
            "matched_laser_count": int(inside.sum()),
            "laser_vertex_indices_zero_based": ids[inside].tolist(),
            "pixels_xy": pixels[inside].tolist(),
        })
        if preview is not None:
            ImageDraw.Draw(preview).polygon(contour.ravel().tolist(), outline="#00ff99", width=4)
    # Preserve all region memberships but write each original vertex only once.
    selected[ids[matched]] = True
    if preview is not None:
        draw = ImageDraw.Draw(preview)
        for x, y in pixels[matched].tolist():
            draw.ellipse((x - 3, y - 3, x + 3, y + 3), fill="#ff3030", outline="black")
        preview.save(overlays / name, quality=92)
    return {
        "image": name, "image_size": size, "distance": record["distance"],
        "matched_front_image": details["matched_front_image"],
        "time_difference_ms": details["time_difference_ms"],
        "projected_pixel_count": len(ids), "matched_laser_count": int(matched.sum()),
        "regions": regions,
    }


def run(args):
    if args.output.exists():
        raise FileExistsError(f"输出目录已存在，请用 --output 指定新目录：{args.output}")
    records = json.loads(args.annotations.read_text(encoding="utf-8-sig"))
    if not isinstance(records, list):
        raise ValueError("标注文件应为按距离排列的记录列表。")
    annotated = [record for record in records if record["left"]]
    if not annotated:
        raise ValueError("标注文件中没有左相机缺陷。")
    points, colors = load_laser(args.laser)
    selected = np.zeros(len(points), dtype=bool)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as temporary:
        staged = Path(temporary) / "result"
        staged.mkdir()
        overlays = staged / "overlays" if args.overlays else None
        if overlays:
            overlays.mkdir()
        frames = [map_frame(record, points, selected, args, overlays) for record in annotated]
        regions = [region for frame in frames for region in frame["regions"]]
        hits = sum(region["matched_laser_count"] > 0 for region in regions)
        count = int(selected.sum())
        report = {
            "annotations": str(args.annotations.resolve()), "images": str(args.images.resolve()),
            "laser": str(args.laser.resolve()), "poses": str(args.poses.resolve()),
            "intrinsics": str(args.left_intrinsics.resolve()), "camera": "left",
            "projection_model": "pinhole", "horizontal_flip": True,
            "visibility": "nearest_positive_camera_z_per_pixel",
            "laser_point_count": len(points), "matched_laser_count": count,
            "frame_count": len(frames), "region_count": len(regions),
            "matched_region_count": hits, "frames": frames,
        }
        (staged / "mapping.json").write_text(
            json.dumps(report, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        if count:
            colors[selected] = [255, 0, 0]
            write_ply(points[selected], colors[selected], staged / "defect_laser.ply")
            write_ply(points, colors, staged / "laser_marked.ply")
        staged.rename(args.output)
    print(f"{len(frames)} left images, {hits}/{len(regions)} regions matched, "
          f"{count}/{len(points)} unique laser points. Output: {args.output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--annotations", type=Path, default=PROJECT_ROOT / "json/defect_infos_by_distance.json")
    parser.add_argument("--images", type=Path, default=PROJECT_ROOT / "images")
    parser.add_argument("--poses", type=Path, default=PROJECT_ROOT / "json/poses.json")
    parser.add_argument("--left-intrinsics", type=Path, default=PROJECT_ROOT / "extrinsics/left_camera_intrinsic.yaml")
    parser.add_argument("--laser", type=Path, default=PROJECT_ROOT / "outputs/456/pipeline/laser/laser.ply")
    parser.add_argument("--output", type=Path, default=PROJECT_ROOT / "outputs/456/left_defects",
                        help="New output directory")
    parser.add_argument("--overlays", action="store_true", help="Draw contours and matching pixels on left images")
    try:
        run(parser.parse_args())
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        parser.exit(2, f"ERROR: {error}\n")


if __name__ == "__main__":
    main()
