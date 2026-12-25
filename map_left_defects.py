"""Compatibility entry point for left-camera batch mapping."""

from argparse import Namespace

from defect_mapping.mapper import batch
from map_side_defects import load_laser, main, read_contour


def _batch_args(args):
    if hasattr(args, "camera"):
        return args
    return Namespace(**vars(args), camera="left", intrinsics=args.left_intrinsics)


def map_frame(record, points, selected, args, overlays):
    return batch.map_frame(record, points, selected, _batch_args(args), overlays)


def run(args):
    return batch.run(_batch_args(args))


if __name__ == "__main__":
    main()
