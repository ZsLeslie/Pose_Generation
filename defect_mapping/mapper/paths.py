"""Resolve dataset paths without importing the pose generation project."""

from pathlib import Path


def left_poses(root):
    path = root / "json/left/poses.json"
    return path if path.is_file() else root / "json/poses.json"


def image_dir(root, side):
    path = root / f"{side}_images"
    return root / "images" if side == "left" and not path.is_dir() else path


def parse_dataset_args(parser, argv, default_root, default_pipeline):
    parser.add_argument("--data-root", type=Path, default=default_root or Path.cwd(),
                        help="Dataset directory used for default paths")
    parser.add_argument("--pipeline", type=Path, help="Directory containing laser/ and sparse_metric/")
    parser.add_argument("--laser", type=Path, help="Override the ASCII XYZ/RGB PLY")
    parser.add_argument("--output", type=Path, help="New output directory")
    args = parser.parse_args(argv)
    if args.pipeline is None:
        args.pipeline = args.data_root / default_pipeline
    return args
