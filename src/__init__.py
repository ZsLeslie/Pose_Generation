"""Camera rig pose generation and metric COLMAP alignment."""

from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SIDE_CAMERAS = ("left", "right")
RIG_CAMERAS = ("left", "mid", "right")
ALL_CAMERAS = ("front", *RIG_CAMERAS)
