"""Defect polygons in original image pixel coordinates."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .file_io import read_json

Point = tuple[int, int]
FORMAT = "defect-regions-v1"


@dataclass(frozen=True)
class Region:
    label: str
    points: tuple[Point, ...]


def valid_polygon(points):
    if len(set(points)) < 3:
        return False
    return sum(x * v - y * u for (x, y), (u, v) in zip(points, points[1:] + points[:1])) != 0


def read_records(path):
    records = read_json(path)
    if not isinstance(records, list):
        raise ValueError("标注文件应为按距离排列的记录列表。")
    return records


def read_batch(path, camera):
    annotated = [record for record in read_records(path) if record[camera]]
    if not annotated:
        raise ValueError(f"标注文件中没有 {camera} 相机缺陷。")
    return annotated


def batch_image_name(record, camera):
    name = record[f"{camera}_image_name"]
    if (not isinstance(name, str) or Path(name).name != name
            or not name.lower().startswith(f"{camera}_")):
        raise ValueError(f"{camera} 图像文件名无效：{name}")
    return name


def read_contour(defect, size):
    # Exported polygons may end on the outer image edge (e.g. y == height).
    points = np.asarray(defect["size"]["contour"])
    if (points.ndim != 2 or points.shape[1] != 2 or points.dtype.kind not in "iu"
            or (points < 0).any() or (points > size).any()
            or not valid_polygon(tuple(map(tuple, points.tolist())))):
        raise ValueError(f"缺陷轮廓无效：{defect['uuid']}")
    return points.astype(np.int32)


def read_annotation(path: Path):
    data = read_json(path)
    if not isinstance(data, dict) or data.get("format") != FORMAT:
        raise ValueError("请选择本工具保存的标注文件。")
    width, height = data["imageWidth"], data["imageHeight"]
    if type(width) is not int or type(height) is not int or min(width, height) <= 0:
        raise ValueError("标注的图像尺寸无效。")
    if not isinstance(data["shapes"], list):
        raise ValueError("缺陷列表格式有误。")
    regions = []
    for item in data["shapes"]:
        label = item["label"]
        points = tuple(tuple(point) for point in item["points"])
        if (item["shape_type"] != "polygon" or not isinstance(label, str) or not label.strip()
                or not all(type(x) is int and type(y) is int and 0 <= x < width and 0 <= y < height
                           for x, y in points) or not valid_polygon(points)):
            raise ValueError("缺陷名称或顶点坐标有误。")
        regions.append(Region(label, points))
    return Path(data["imagePath"]), (width, height), regions
