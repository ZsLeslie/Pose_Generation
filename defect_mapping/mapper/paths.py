"""Resolve dataset paths without importing the pose generation project."""

from pathlib import Path


def left_poses(root):
    path = root / "json/left/poses.json"
    return path if path.is_file() else root / "json/poses.json"


def image_dir(root, side):
    path = root / f"{side}_images"
    return root / "images" if side == "left" and not path.is_dir() else path


def add_side_args(parser):
    parser.add_argument("--camera", choices=("left", "right"), default="left")
    parser.add_argument("--images", type=Path, help="Image directory for the selected camera")
    parser.add_argument("--poses", type=Path, help="Metric rig poses JSON")
    calibration = parser.add_mutually_exclusive_group()
    calibration.add_argument("--intrinsics", type=Path, help="Selected camera's OpenCV calibration YAML")
    calibration.add_argument("--left-intrinsics", type=Path)
    calibration.add_argument("--right-intrinsics", type=Path)


def resolve_side_paths(parser, args):
    side, root = args.camera, args.data_root
    if (side == "right" and args.left_intrinsics) or (side == "left" and args.right_intrinsics):
        parser.error("相机内参与 --camera 指定的相机不一致。")
    args.images = args.images or image_dir(root, side)
    args.poses = args.poses or (left_poses(root) if side == "left" else root / "json/right/poses.json")
    args.intrinsics = (args.intrinsics or args.left_intrinsics or args.right_intrinsics
                       or root / f"extrinsics/{side}_camera_intrinsic.yaml")


def parse_dataset_args(parser, argv, default_root=None):
    parser.add_argument("--data-root", type=Path, default=default_root or Path.cwd(),
                        help="Dataset directory used for default paths")
    parser.add_argument("--laser", type=Path, help="Override the ASCII XYZ/RGB PLY")
    parser.add_argument("--output", type=Path, help="New output directory")
    return parser.parse_args(argv)


def add_front_options(parser):
    parser.add_argument("--model", type=Path,
                        help="Metric COLMAP model directory (default: <data-root>/pipeline/sparse_metric)")
    parser.add_argument("--depth-dir", type=Path, help="Front depth PNG directory")
    parser.add_argument("--depth-scale", type=float, default=1000.0)
    parser.add_argument("--tolerance", type=float, default=0.10, help="Maximum camera Z difference in meters")
