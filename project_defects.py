"""Overlay a world-space defect PLY on annotated left camera images."""

import argparse
import json
import tempfile
from pathlib import Path

import cv2
from PIL import Image, ImageDraw

from map_defects import load_laser
from src import PROJECT_ROOT
from src.annotations import read_annotation
from src.side_camera import match_side_regions, project_side_points


def render_frame(annotation, points, poses, intrinsics, output):
    reference, size, regions = read_annotation(annotation)
    if not reference.name.lower().startswith("left_") or not regions:
        return None
    ids, xy, details = project_side_points(
        reference.name, size, points, poses_path=poses, intrinsics_path=intrinsics)
    matched, results = match_side_regions(regions, ids, xy)
    with Image.open(annotation.parent / reference) as source:
        if source.size != size:
            raise ValueError(f"{reference} 原图尺寸 {source.size} 与标注尺寸 {size} 不一致。")
        image = source.convert("RGB")
    draw = ImageDraw.Draw(image)
    for region in regions:
        draw.polygon(region.points, outline="black", width=6)
        draw.polygon(region.points, outline="#00ff99", width=4)
    for u, v in xy:
        x, y = min(round(u), size[0] - 1), min(round(v), size[1] - 1)
        draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill="#ff3030", outline="black")
    overlay = annotation.with_suffix(".png").name
    image.save(output / overlay)
    return {
        "image": reference.name, "annotation": annotation.name, "overlay": overlay,
        "image_size": size, **details, "in_frame_count": len(ids),
        "inside_annotation_count": len(matched),
        "regions": [{"label": r["label"], "count": r["matched_laser_count"]} for r in results],
        "projected_points": [
            {"vertex_index": int(i), "x": float(x), "y": float(y)}
            for i, (x, y) in zip(ids, xy)
        ],
    }


def run(args):
    if args.output.exists():
        raise FileExistsError(f"请指定新的输出目录：{args.output}")
    points, _ = load_laser(args.laser)
    frames = []
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as temporary:
        staged = Path(temporary) / "result"
        staged.mkdir()
        for path in sorted(args.images.glob("*.defects.json")):
            frame = render_frame(path, points, args.poses, args.left_intrinsics, staged)
            if frame is not None:
                frames.append(frame)
                print(f"{frame['image']}  dt={frame['time_difference_ms']:g} ms  "
                      f"in frame={frame['in_frame_count']}/{len(points)}  "
                      f"inside polygons={frame['inside_annotation_count']}")
        if not frames:
            raise ValueError(f"{args.images} 中没有包含左图缺陷多边形的 *.defects.json。")
        report = {"laser": str(args.laser.resolve()), "point_count": len(points), "frames": frames}
        (staged / "projection.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        staged.rename(args.output)
    print(f"Output: {args.output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("laser", type=Path, help="ASCII defect_laser.ply from map_defects.py")
    parser.add_argument("--images", type=Path, default=PROJECT_ROOT / "images")
    parser.add_argument("--poses", type=Path, default=PROJECT_ROOT / "json/poses.json")
    parser.add_argument("--left-intrinsics", type=Path, default=PROJECT_ROOT / "extrinsics/left_camera_intrinsic.yaml")
    parser.add_argument("--output", type=Path, required=True, help="New output directory")
    try:
        run(parser.parse_args())
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        parser.exit(2, f"ERROR: {error}\n")


if __name__ == "__main__":
    main()
