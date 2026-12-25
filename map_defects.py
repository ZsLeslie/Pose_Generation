"""Compatibility entry point for defect_mapping.mapper.single."""

from pathlib import Path

from defect_mapping.mapper import single
from defect_mapping.mapper.single import load_camera, load_depth, map_regions, project_laser, run
from defect_mapping.mapper.ply import load_laser, write_ply

PROJECT_ROOT = Path(__file__).resolve().parent


def parse_args(argv=None):
    return single.parse_args(argv, default_root=PROJECT_ROOT, default_pipeline="outputs/456/pipeline")


def main():
    single.main(default_root=PROJECT_ROOT, default_pipeline="outputs/456/pipeline")


if __name__ == "__main__":
    main()
