"""Overlay a world-space defect PLY on annotated left or right camera images."""

import argparse
import json
import tempfile
from dataclasses import dataclass
from pathlib import Path

import cv2
from PIL import Image, ImageDraw

from .annotations import Region, batch_image_name, read_annotation, read_batch, read_contour
from .paths import add_camera_args, resolve_side_paths
from .ply import load_laser
from .side_camera import match_side_regions, project_side_points


@dataclass(frozen=True)
class AnnotatedImage:
    path: Path
    size: tuple[int, int]
    regions: list[Region]
    annotation: Path
    overlay: str


def annotated_images(args):
    """Prefer manual annotations unless a batch file was explicitly selected."""
    if args.annotations is None:
        found = False
        for path in sorted(args.images.glob("*.defects.json")):
            reference, size, regions = read_annotation(path)
            if regions and reference.name.lower().startswith(f"{args.camera}_"):
                found = True
                yield AnnotatedImage(path.parent / reference, size, regions, path, path.with_suffix(".png").name)
        if found:
            return

    path = args.annotations or args.data_root / "json/defect_infos_by_distance.json"
    by_image = {}
    for record in read_batch(path, args.camera):
        name = batch_image_name(record, args.camera)
        by_image.setdefault(name, []).extend(record[args.camera])
    for name, defects in by_image.items():
        image = args.images / name
        with Image.open(image) as source:
            size = source.size
        regions = [Region(d["uuid"], tuple(map(tuple, read_contour(d, size).tolist()))) for d in defects]
        yield AnnotatedImage(image, size, regions, path, name + ".png")


def render_frame(frame, points, args, output):
    with Image.open(frame.path) as source:
        if source.size != frame.size:
            raise ValueError(f"{frame.path} 原图尺寸 {source.size} 与标注尺寸 {frame.size} 不一致。")
        image = source.convert("RGB")
    ids, xy, details = project_side_points(
        frame.path.name, frame.size, points, poses_path=args.poses, intrinsics_path=args.intrinsics)
    matched, results = match_side_regions(frame.regions, ids, xy)
    draw = ImageDraw.Draw(image)
    for region in frame.regions:
        draw.polygon(region.points, outline="black", width=6)
        draw.polygon(region.points, outline="#00ff99", width=4)
    for u, v in xy:
        x, y = min(round(u), image.width - 1), min(round(v), image.height - 1)
        draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill="#ff3030", outline="black")
    image.save(output / frame.overlay)
    return {
        "image": frame.path.name, "annotation": frame.annotation.name, "overlay": frame.overlay,
        "image_size": frame.size, **details, "in_frame_count": len(ids),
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
        for item in annotated_images(args):
            frame = render_frame(item, points, args, staged)
            frames.append(frame)
            print(f"{frame['image']}  dt={frame['time_difference_ms']:g} ms  "
                  f"in frame={frame['in_frame_count']}/{len(points)}  "
                  f"inside polygons={frame['inside_annotation_count']}")
        report = {"laser": str(args.laser.resolve()), "camera": args.camera,
                  "point_count": len(points), "frame_count": len(frames), "frames": frames}
        (staged / "projection.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        staged.rename(args.output)
    print(f"Output: {args.output}")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    add_camera_args(parser, ("left", "right"))
    parser.add_argument("laser", type=Path, help="ASCII defect_laser.ply from defect_mapping")
    parser.add_argument("--data-root", type=Path, default=Path.cwd(), help="Dataset directory for default paths")
    parser.add_argument("--annotations", type=Path,
                        help="Batch JSON. By default use *.defects.json, then json/defect_infos_by_distance.json")
    parser.add_argument("--output", type=Path, required=True, help="New output directory")
    args = parser.parse_args(argv)
    resolve_side_paths(args)
    return args


def main():
    try:
        run(parse_args())
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        raise SystemExit(f"ERROR: {error}") from error
