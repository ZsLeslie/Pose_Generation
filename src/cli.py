"""Shared command-line options for reconstruction and defect workflows."""

import argparse
from pathlib import Path

from . import SIDE_CAMERAS


def add_front_options(parser, *, name_pattern="front_*", frame="work"):
    parser.add_argument("--front-name-pattern", default=name_pattern)
    parser.add_argument("--front-camera-id", type=int)
    if frame is not None:
        parser.add_argument("--front-frame", choices=("work", "capture"), default=frame,
                            help="Front optical frame used by the supplied extrinsics")


def add_alignment_options(parser, *, colmap_bin="colmap"):
    parser.add_argument("--reference-image", help="Reference front image (default: first registered)")
    parser.add_argument("--colmap-bin", default=colmap_bin, help="COLMAP executable path or command")


def add_laser_options(parser, *, scan, distance_step, sparse_alignment, pipeline=False):
    parser.add_argument("--scan", type=Path, default=scan, help="LaserScan JSON Lines file")
    parser.add_argument("--laser-extrinsics", type=Path,
                        help="Optional OpenCV YAML containing H_front_from_laser and translation_unit: m")
    parser.add_argument("--sparse-alignment", action=argparse.BooleanOptionalAction,
                        default=sparse_alignment,
                        help="Refine laser extrinsics and range offset using COLMAP points (default: enabled)")
    parser.add_argument("--laser-distance-step" if pipeline else "--distance-step",
                        type=float, default=distance_step,
                        help="Distance grid in meters (0 selects all unique distances)")
    parser.add_argument("--keep-laser-pose-outliers" if pipeline else "--keep-pose-outliers",
                        action="store_true", help="Disable pose-outlier exclusion for laser interpolation")


def add_side_options(parser, *, infer=False):
    if not infer:
        parser.add_argument("--camera", choices=SIDE_CAMERAS, default="left")
        parser.add_argument("--images", type=Path, help="Override the side image directory")
    parser.add_argument("--poses", type=Path, help="Override json/<camera>/poses.json")
    parser.add_argument("--intrinsics", type=Path, help="Override the side calibration YAML")
    # Legacy per-camera flags are still accepted by the original commands.
    for side in SIDE_CAMERAS:
        parser.add_argument(f"--{side}-intrinsics", type=Path)
        if infer:
            parser.add_argument(f"--{side}-poses", type=Path)


def side_paths(root, side, args):
    if side not in SIDE_CAMERAS:
        raise ValueError(f"未知侧相机：{side}")
    images = getattr(args, "images", None)
    if images is None:
        images = root / f"{side}_images"
        if side == "left" and not images.is_dir():
            images = root / "images"
    poses = getattr(args, f"{side}_poses", None) or args.poses
    if poses is None:
        poses = root / "json" / side / "poses.json"
        if side == "left" and not poses.is_file():
            poses = root / "json/poses.json"
    intrinsics = (getattr(args, "intrinsics", None) or getattr(args, f"{side}_intrinsics", None)
                  or root / f"extrinsics/{side}_camera_intrinsic.yaml")
    return images, poses, intrinsics


def parse_side_args(parser, argv, root):
    args = parser.parse_args(argv)
    for side in SIDE_CAMERAS:
        if getattr(args, f"{side}_intrinsics") and (side != args.camera or args.intrinsics):
            parser.error(f"--{side}-intrinsics 与 --camera 或 --intrinsics 冲突。")
    args.images, args.poses, args.intrinsics = side_paths(root, args.camera, args)
    return args


def add_depth_options(parser, default_dir=None):
    parser.add_argument("--depth-dir", type=Path, default=default_dir, help="Front depth PNG directory")
    parser.add_argument("--depth-scale", type=float, default=1000.0)
    parser.add_argument("--tolerance", type=float, default=0.10, help="Maximum camera Z difference in meters")


def run_defect_command(run, args):
    """Give all mapping and projection commands the same input error handling."""
    import cv2

    try:
        run(args)
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        raise SystemExit(f"ERROR: {error}") from error
