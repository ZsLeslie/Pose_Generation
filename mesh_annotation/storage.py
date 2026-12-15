"""Portable annotations and non-overwriting, reproducible PLY exports."""

import hashlib
import json
import tempfile
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

import numpy as np

from map_defects import load_laser
from src.pointcloud import write_ply

from .camera import View
from .glb import Mesh, load_mesh
from .mapping import Mapper, Region


def _digest(path):
    checksum = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(block)
    return checksum.hexdigest()


@dataclass
class Dataset:
    mesh: Mesh
    points: np.ndarray
    colors: np.ndarray
    mapper: Mapper
    sources: dict

    @classmethod
    def load(cls, mesh_path, laser_path):
        mesh = load_mesh(mesh_path)
        points, colors = load_laser(laser_path)
        mapper = Mapper(mesh.vertices, mesh.triangles, points)
        sources = {key: {"name": path.name, "sha256": _digest(path)}
                   for key, path in (("mesh", mesh_path), ("laser", laser_path))}
        return cls(mesh, points, colors, mapper, sources)


FORMAT = "mesh-laser-regions-v1"


def restore(path, data):
    doc = json.loads(path.read_text(encoding="utf-8-sig"))
    if doc["format"] != FORMAT:
        raise ValueError("请选择本程序导出的 annotations.json。")
    for name, source in data.sources.items():
        if doc["sources"][name]["sha256"] != source["sha256"]:
            raise ValueError(f"{name} 文件与标注时使用的文件不一致。")
    matches = []
    for item in doc["regions"]:
        camera = item["view"]
        camera["eye"] = tuple(camera["eye"])
        region = Region(item["label"], View(**camera), tuple(map(tuple, item["polygon"])),
                        float(item["tolerance_m"]))
        matches.append(data.mapper.match(region))
    return matches


def _write_json(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                    encoding="utf-8")


def export(root: Path, data: Dataset, matches):
    if not matches:
        raise ValueError("请先标注区域。")
    mask = data.mapper.mask(matches)
    annotations = {
        "format": FORMAT, "sources": data.sources,
        "coordinates": "World meters, polygon on the unit-depth camera plane, +x right, +y down",
        "regions": [asdict(m.region) for m in matches],
    }
    report = {
        "laser_point_count": len(mask), "matched_laser_count": int(mask.sum()),
        "regions": [{
            "label": m.region.label, "tolerance_m": m.region.tolerance_m,
            "visible_before_distance_filter": m.visible_count,
            "matched_laser_count": len(m.indices),
            "median_surface_distance_m": (float(np.median(data.mapper.distance[m.indices]))
                                          if len(m.indices) else None),
            "laser_vertex_indices_zero_based": m.indices.tolist(),
        } for m in matches],
    }
    root.mkdir(parents=True, exist_ok=True)
    target = root / datetime.now().strftime("run_%Y%m%d_%H%M%S_%f")
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        staged = Path(tmp) / "result"
        staged.mkdir()
        _write_json(staged / "annotations.json", annotations)
        _write_json(staged / "mapping.json", report)
        if mask.any():
            colors = data.colors.copy()
            colors[mask] = [255, 0, 0]
            write_ply(data.points, colors, staged / "laser_marked.ply")
            write_ply(data.points[mask], colors[mask], staged / "defect_laser.ply")
        staged.rename(target)
    return target
