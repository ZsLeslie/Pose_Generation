"""Compatibility entry point for the original left-camera batch mapper."""

from argparse import Namespace

from map_side_defects import main, run as run_side
from src.defect_overlays import read_contour
from src.pointcloud import load_laser


def run(args):
    """Accept the original Python API with left_intrinsics and no camera flag."""
    if not hasattr(args, "camera"):
        args = Namespace(**vars(args), camera="left", intrinsics=args.left_intrinsics)
    return run_side(args)


if __name__ == "__main__":
    main()
