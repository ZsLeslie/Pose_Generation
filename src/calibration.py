"""OpenCV YAML calibration for rig cameras and the laser mount."""

from contextlib import contextmanager
from pathlib import Path

import cv2
import numpy as np

from . import RIG_CAMERAS
from .geometry import validate_transform


@contextmanager
def _open_yaml(path):
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(path)
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    try:
        if not storage.isOpened():
            raise ValueError(f"Cannot open OpenCV YAML: {path}")
        yield storage
    finally:
        storage.release()


def _read_transform(storage, key):
    node = storage.getNode(key)
    if node.empty():
        raise ValueError(f"Missing extrinsics matrix: {key}")
    return validate_transform(node.mat(), key)


def _require_meters(storage):
    unit = storage.getNode("translation_unit").string()
    if unit != "m":
        raise ValueError(f"Expected translation_unit: m, got {unit!r}")
    return unit


def load_side_intrinsics(path):
    with _open_yaml(path) as storage:
        size = tuple(int(storage.getNode(key).real()) for key in ("image_width", "image_height"))
        matrix = storage.getNode("camera_matrix").mat()
    if matrix is None or matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError("侧相机标定文件缺少有效的相机矩阵。")
    return size, matrix


def load_extrinsics(path: Path, front_frame: str = "work"):
    if front_frame not in ("work", "capture"):
        raise ValueError("front_frame must be work or capture")
    with _open_yaml(path) as storage:
        unit = _require_meters(storage)
        reference = storage.getNode("reference_camera").string()
        if reference != "front":
            raise ValueError(f"Expected reference_camera: front, got {reference!r}")
        transforms = {camera: _read_transform(storage, f"H_{camera}_from_front") for camera in RIG_CAMERAS}
        # These matrices ALREADY include the YAML's front-work pitch conversion.
        if front_frame == "capture":
            work_from_capture = _read_transform(storage, "H_front_work_from_front_capture")
            transforms = {name: matrix @ work_from_capture for name, matrix in transforms.items()}
        approximate = storage.getNode("extrinsics_approximate")
        metadata = {
            "translation_unit": unit, "reference_camera": reference,
            "front_pose": storage.getNode("front_pose").string(),
            "extrinsics_approximate": None if approximate.empty() else bool(approximate.real()),
            "accuracy_note": storage.getNode("accuracy_note").string(),
        }
        return transforms, metadata


def load_laser_extrinsics(path=None):
    """H_front_from_laser maps source-script laser-local coordinates into front."""
    if path is None:
        # On this rig, positive scan angles point toward the front camera's left.
        matrix = np.array([
            [-1., 0, 0, -0.036],
            [0, 0, -1, 0.032258],
            [0, -1, 0, -0.4425],
            [0, 0, 0, 1],
        ])
        return matrix, "built-in mounting with horizontal scan direction verified on dataset 456"
    with _open_yaml(path) as storage:
        _require_meters(storage)
        return _read_transform(storage, "H_front_from_laser"), str(Path(path).resolve())
