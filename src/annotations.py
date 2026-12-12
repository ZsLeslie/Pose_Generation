"""Defect polygons in original image pixel coordinates."""

import json
from dataclasses import dataclass
from pathlib import Path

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
    data = json.loads(path.read_text(encoding="utf-8-sig"))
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
