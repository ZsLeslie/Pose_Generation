"""Compatibility entry point for defect_mapping.mapper.batch."""

from pathlib import Path

from defect_mapping.mapper import batch
from defect_mapping.mapper.batch import map_frame, read_contour, run
from defect_mapping.mapper.ply import load_laser, write_ply

PROJECT_ROOT = Path(__file__).resolve().parent


def parse_args(argv=None):
    return batch.parse_args(argv, default_root=PROJECT_ROOT, default_pipeline="outputs/456/pipeline")


def main():
    batch.main(default_root=PROJECT_ROOT, default_pipeline="outputs/456/pipeline")


if __name__ == "__main__":
    main()
