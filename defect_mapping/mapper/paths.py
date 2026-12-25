"""Resolve dataset paths without importing the pose generation project."""

from pathlib import Path


def left_poses(root):
    path = root / "json/left/poses.json"
    return path if path.is_file() else root / "json/poses.json"


def image_dir(root, side):
    path = root / f"{side}_images"
    return root / "images" if side == "left" and not path.is_dir() else path


def add_camera_args(parser, cameras):
    parser.add_argument("--camera", choices=cameras, default="left")
    parser.add_argument("--images", type=Path, help="Image directory for the selected camera")
    side = parser.add_argument_group("Left and right cameras")
    side.add_argument("--poses", type=Path, help="Metric rig poses JSON")
    side.add_argument("--intrinsics", type=Path, help="Selected camera's OpenCV calibration YAML")


def resolve_side_paths(args):
    side, root = args.camera, args.data_root
    args.images = args.images or image_dir(root, side)
    args.poses = args.poses or (left_poses(root) if side == "left" else root / "json/right/poses.json")
    args.intrinsics = args.intrinsics or root / f"extrinsics/{side}_camera_intrinsic.yaml"


def parse_dataset_args(parser, argv):
    parser.add_argument("--data-root", type=Path, default=Path.cwd(),
                        help="Dataset directory used for default paths")
    parser.add_argument("--laser", type=Path, help="Override the ASCII XYZ/RGB PLY")
    parser.add_argument("--output", type=Path, help="New output directory")
    return parser.parse_args(argv)


def add_front_options(parser):
    parser.add_argument("--undistorted", action="store_true", help="Labels are already rectified, skip conversion")
    parser.add_argument("--annotation-calibration", type=Path,
                        help="Original calibration for labels (default: calib_front.json next to the image directory)")
    parser.add_argument("--model", type=Path,
                        help="Metric COLMAP model directory (default: pipeline/sparse_metric in the task directory)")
    parser.add_argument("--depth-dir", type=Path, help="Front depth PNG directory")
    parser.add_argument("--depth-scale", type=float, default=1000.0)
    parser.add_argument("--tolerance", type=float, default=0.10, help="Maximum camera Z difference in meters")


def resolve_front_paths(args, *, raw=False):
    root = args.data_root
    if args.images is None:
        if raw:
            args.images = root / "images" if (root / "images").is_dir() else root / "image"
        else:
            args.images = root / "images_undistorted"
    if not (raw or args.undistorted or args.annotation_calibration):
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
    return base
