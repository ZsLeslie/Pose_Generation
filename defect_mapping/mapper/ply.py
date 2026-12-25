"""XYZ/RGB ASCII PLY input and output, preserving the source vertex order."""

from pathlib import Path

import numpy as np


def load_laser(path):
    """Read the ASCII XYZ/RGB PLY with x y z red green blue properties."""
    with path.open("rb") as stream:
        if stream.readline().strip() != b"ply" or stream.readline().strip() != b"format ascii 1.0":
            raise ValueError("请输入 ASCII PLY 1.0 格式的点云。")
        fields = []
        count = 0
        for line in stream:
            parts = line.split()
            if parts[:2] == [b"element", b"vertex"]:
                count = int(parts[2])
            elif parts[:1] == [b"property"]:
                fields.append(parts[-1])
            elif parts == [b"end_header"]:
                break
        if count <= 0 or fields != b"x y z red green blue".split():
            raise ValueError("需要包含 XYZ 和 RGB 的激光点云。")
        data = np.loadtxt(stream, ndmin=2)
    if data.shape != (count, 6) or not np.isfinite(data).all():
        raise ValueError("激光点云数量或坐标异常。")
    return data[:, :3], data[:, 3:].astype(np.uint8)


def write_ply(points, colors, path):
    """Write XYZ and RGB vertices in ASCII PLY format."""
    points = np.asarray(points, dtype=np.float64)
    colors = np.asarray(colors, dtype=np.uint8)
    if points.ndim != 2 or points.shape[1] != 3 or colors.shape != points.shape:
        raise ValueError("PLY requires equally sized N x 3 position and color arrays")
    if not np.isfinite(points).all():
        raise ValueError("PLY contains nonfinite coordinates")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii", newline="\n") as stream:
        stream.write(f"ply\nformat ascii 1.0\nelement vertex {len(points)}\n")
        stream.write("property float x\nproperty float y\nproperty float z\n")
        stream.write("property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
        for start in range(0, len(points), 65536):
            values = np.column_stack([points[start:start + 65536], colors[start:start + 65536]])
            np.savetxt(stream, values, fmt=["%.6f"] * 3 + ["%d"] * 3)
