"""Map left or right camera contours in defect_infos_by_distance.json to a stitched laser PLY."""

import argparse
from pathlib import Path

import numpy as np
from PIL import Image

from src import PROJECT_ROOT
from src.annotations import read_records
from src.cli import add_side_options, parse_side_args, run_defect_command
from src.defect_overlays import contour_hits, draw_contour, draw_points, read_contour
from src.file_io import result_directory, write_json
from src.pointcloud import load_laser, write_laser_selection
from src.side_camera import SideCamera


def map_frame(record, points, selected, args, overlays, camera=None):
    name = record[f"{args.camera}_image_name"]
    if (not isinstance(name, str) or Path(name).name != name
            or not name.lower().startswith(f"{args.camera}_")):
        raise ValueError(f"{args.camera} 相机图像文件名无效：{name}")
    with Image.open(args.images / name) as source:
        size = source.size
        preview = source.convert("RGB") if overlays else None
    camera = camera or SideCamera(args.camera, args.poses, args.intrinsics)
    ids, pixels, details = camera.project(name, size, points, nearest_per_pixel=True)
    matched = np.zeros(len(ids), dtype=bool)
    regions = []
    for region, contour, inside, area in contour_hits(record[args.camera], size, pixels):
        matched |= inside
        region.update(mask_pixel_count=area, matched_laser_count=int(inside.sum()),
                      laser_vertex_indices_zero_based=ids[inside].tolist(),
                      pixels_xy=pixels[inside].tolist())
        regions.append(region)
        if preview is not None:
            draw_contour(preview, contour)
    # Preserve all region memberships but write each original vertex only once.
    selected[ids[matched]] = True
    if preview is not None:
        draw_points(preview, pixels[matched])
        preview.save(overlays / name, quality=92)
    return {
        "image": name, "image_size": size, "distance": record["distance"],
        "matched_front_image": details["matched_front_image"],
        "time_difference_ms": details["time_difference_ms"],
        "projected_pixel_count": len(ids), "matched_laser_count": int(matched.sum()),
        "regions": regions,
    }


def run(args):
    with result_directory(args.output) as staged:
        records = read_records(args.annotations)
        annotated = [record for record in records if record[args.camera]]
        if not annotated:
            raise ValueError(f"标注文件中没有 {args.camera} 相机缺陷。")
        points, colors = load_laser(args.laser)
        selected = np.zeros(len(points), dtype=bool)
        overlays = staged / "overlays" if args.overlays else None
        if overlays:
            overlays.mkdir()
        camera = SideCamera(args.camera, args.poses, args.intrinsics)
        frames = [map_frame(record, points, selected, args, overlays, camera) for record in annotated]
        regions = [region for frame in frames for region in frame["regions"]]
        hits = sum(region["matched_laser_count"] > 0 for region in regions)
        count = int(selected.sum())
        report = {
            "annotations": str(args.annotations.resolve()), "images": str(args.images.resolve()),
            "laser": str(args.laser.resolve()), "poses": str(args.poses.resolve()),
            "intrinsics": str(args.intrinsics.resolve()), "camera": args.camera,
            "projection_model": "pinhole", "horizontal_flip": True,
            "visibility": "nearest_positive_camera_z_per_pixel",
            "laser_point_count": len(points), "matched_laser_count": count,
            "frame_count": len(frames), "region_count": len(regions),
            "matched_region_count": hits, "frames": frames,
        }
        write_json(staged / "mapping.json", report, indent=None)
        write_laser_selection(staged, points, colors, selected)
    print(f"{len(frames)} {args.camera} images, {hits}/{len(regions)} regions matched, "
          f"{count}/{len(points)} unique laser points. Output: {args.output}")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    add_side_options(parser)
    parser.add_argument("--annotations", type=Path, default=PROJECT_ROOT / "json/defect_infos_by_distance.json")
    parser.add_argument("--laser", type=Path, default=PROJECT_ROOT / "outputs/456/pipeline/laser/laser.ply")
    parser.add_argument("--output", type=Path, help="New output directory (default: outputs/456/<camera>_defects)")
    parser.add_argument("--overlays", action="store_true", help="Draw contours and matching pixels on images")
    args = parse_side_args(parser, argv, PROJECT_ROOT)
    args.output = args.output or PROJECT_ROOT / f"outputs/456/{args.camera}_defects"
    return args


def main():
    run_defect_command(run, parse_args())


if __name__ == "__main__":
    main()
