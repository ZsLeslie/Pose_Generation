"""Defect polygons in original image pixel coordinates."""

import os
import tempfile
from dataclasses import dataclass
from pathlib import Path

from .file_io import read_json, write_json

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


def sidecar(image_path):
    return image_path.with_name(image_path.name + ".defects.json")


def save_regions(path, image_path, size, regions):
    try:
        image_ref = os.path.relpath(image_path, path.parent)
    except ValueError:  # Windows paths on different drives
        image_ref = str(image_path)
    data = {
        "format": FORMAT,
        "imagePath": image_ref,
        "imageWidth": size[0],
        "imageHeight": size[1],
        "shapes": [
            {"label": region.label, "shape_type": "polygon", "points": region.points}
            for region in regions
        ],
    }
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
    try:
        write_json(temporary, data)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def read_records(path):
    records = read_json(path)
    if not isinstance(records, list):
        raise ValueError("标注文件应为按距离排列的记录列表。")
    return records
