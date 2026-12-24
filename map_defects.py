"""Map front polygons with OpenMVS depth or project directly into undistorted left and right images."""

import argparse
from pathlib import Path

import numpy as np

from src import PROJECT_ROOT, SIDE_CAMERAS
from src.annotations import read_annotation
from src.cli import add_depth_options, add_side_options, run_defect_command, side_paths
from src.colmap_io import load_camera, load_front_intrinsics
from src.file_io import result_directory, write_json
from src.pointcloud import load_laser, write_laser_selection, write_ply
from src.projection import check_depth, load_depth, map_regions, project_laser, validate_depth_options
from src.side_camera import map_side_regions


def run(args):
    reference, size, regions = read_annotation(args.annotation)
    if not regions:
        raise ValueError("请先在图片上标注至少一个缺陷。")
    corrected = args.pipeline / "laser_corrected" / "laser.ply"
    laser_path = args.laser or (corrected if corrected.is_file() else args.pipeline / "laser" / "laser.ply")
    output = args.output or args.pipeline.parent / "defects" / reference.stem
    with result_directory(output) as staged:
        points, colors = load_laser(laser_path)
        side = reference.name.lower().partition("_")[0]
        if side in SIDE_CAMERAS:
            _, poses, intrinsics = side_paths(PROJECT_ROOT, side, args)
            indices, results, details = map_side_regions(
                reference.name, size, regions, points, poses_path=poses, intrinsics_path=intrinsics)
            world = np.empty((0, 3))
            print(f"{details['camera'].capitalize()} camera: {details['matched_front_image']} "
                  f"({details['time_difference_ms']:g} ms), mirrored horizontal pixels, no occlusion filtering.")
        else:
            validate_depth_options(args.depth_scale, args.tolerance)
            model = args.pipeline / "sparse_metric"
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
            "laser": str(laser_path.resolve()), "image_size": size, "laser_point_count": len(points),
            **details,
            "matched_laser_count": len(indices), "depth_point_count": len(world),
            "regions": results,
        }
        if len(world):
            write_ply(world, np.broadcast_to([0, 190, 255], world.shape), staged / "defect_depth.ply")
        write_laser_selection(staged, points, colors, indices)
        write_json(staged / "mapping.json", report)
    print(f"{len(world)} depth samples, {len(indices)} matched laser points. Output: {output}")
    if not len(indices):
        print("No laser points matched. Check camera alignment and laser coverage.")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("annotation", type=Path, help="Annotation JSON saved by annotate.py")
    parser.add_argument("--pipeline", type=Path, default=PROJECT_ROOT / "outputs/456/pipeline")
    parser.add_argument("--laser", type=Path, help="Defaults to laser_corrected/laser.ply, then laser/laser.ply")
    add_side_options(parser, infer=True)
    add_depth_options(parser, PROJECT_ROOT / "depth")
    parser.add_argument("--output", type=Path, help="New result directory")
    return parser.parse_args(argv)


def main():
    run_defect_command(run, parse_args())


if __name__ == "__main__":
    main()
