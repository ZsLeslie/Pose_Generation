"""Overlay a world-space defect PLY on annotated side camera images."""

import argparse
from pathlib import Path

import numpy as np
from PIL import Image

from src import PROJECT_ROOT, SIDE_CAMERAS
from src.annotations import read_annotation
from src.cli import add_side_options, parse_side_args, run_defect_command, side_paths
from src.defect_overlays import draw_contour, draw_points
from src.file_io import result_directory, write_json
from src.pointcloud import load_laser
from src.side_camera import SideCamera, match_side_regions


def render_frame(annotation, points, poses, intrinsics, output, *, camera=None):
    reference, size, regions = read_annotation(annotation)
    side = reference.name.lower().partition("_")[0]
    if not regions or side not in SIDE_CAMERAS or (camera is not None and side != camera.side):
        return None
    camera = camera or SideCamera(side, poses, intrinsics)
    ids, xy, details = camera.project(reference.name, size, points)
    matched, results = match_side_regions(regions, ids, xy)
    with Image.open(annotation.parent / reference) as source:
        if source.size != size:
            raise ValueError(f"{reference} 原图尺寸 {source.size} 与标注尺寸 {size} 不一致。")
        image = source.convert("RGB")
    for region in regions:
        draw_contour(image, region.points, border=True)
    pixels = np.minimum(np.rint(xy).astype(int), np.array(size) - 1)
    draw_points(image, pixels, radius=4)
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
    with result_directory(args.output) as staged:
        points, _ = load_laser(args.laser)
        frames = []
        side = getattr(args, "camera", "left")
        images, poses, intrinsics = side_paths(PROJECT_ROOT, side, args)
        camera = SideCamera(side, poses, intrinsics)
        for path in sorted(images.glob("*.defects.json")):
            frame = render_frame(path, points, poses, intrinsics, staged, camera=camera)
            if frame is not None:
                frames.append(frame)
                print(f"{frame['image']}  dt={frame['time_difference_ms']:g} ms  "
                      f"in frame={frame['in_frame_count']}/{len(points)}  "
                      f"inside polygons={frame['inside_annotation_count']}")
        if not frames:
            raise ValueError(f"{images} 中没有包含 {side} 相机缺陷多边形的 *.defects.json。")
        report = {"laser": str(args.laser.resolve()), "point_count": len(points), "frames": frames}
        write_json(staged / "projection.json", report)
    print(f"Output: {args.output}")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("laser", type=Path, help="ASCII defect_laser.ply from map_defects.py")
    add_side_options(parser)
    parser.add_argument("--output", type=Path, required=True, help="New output directory")
    return parse_side_args(parser, argv, PROJECT_ROOT)


def main():
    run_defect_command(run, parse_args())


if __name__ == "__main__":
    main()
