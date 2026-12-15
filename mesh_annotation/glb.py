"""Read the single-material, untransformed OpenMVS GLB used by task 456."""

import json
import struct
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


@dataclass
class Mesh:
    vertices: np.ndarray
    triangles: np.ndarray
    uv: np.ndarray
    texture: np.ndarray  # RGB, origin at the top left


def _chunks(path):
    with path.open("rb") as stream:
        magic, version, length = struct.unpack("<4sII", stream.read(12))
        if (magic, version, length) != (b"glTF", 2, path.stat().st_size):
            raise ValueError("需要完整的 GLB 2.0 文件。")
        size, kind = struct.unpack("<I4s", stream.read(8))
        if kind != b"JSON":
            raise ValueError("缺少 GLB JSON 数据。")
        doc = json.loads(stream.read(size))
        size, kind = struct.unpack("<I4s", stream.read(8))
        data = stream.read(size)
        if kind != b"BIN\0" or len(data) != size:
            raise ValueError("缺少 GLB 内嵌二进制数据。")
    return doc, memoryview(data)


def _view(doc, data, index):
    spec = doc["bufferViews"][index]
    start = spec.get("byteOffset", 0)
    end = start + spec["byteLength"]
    if spec["buffer"] != 0 or start < 0 or end > len(data):
        raise ValueError("无效的 GLB 缓冲区。")
    return data[start:end]


def _array(doc, data, index, kind):
    spec = doc["accessors"][index]
    types = {5121: "u1", 5123: "<u2", 5125: "<u4"} if kind == "SCALAR" else {5126: "<f4"}
    if spec["type"] != kind or spec["componentType"] not in types or "sparse" in spec:
        raise ValueError(f"不支持的 GLB 数据类型，accessor {index}")
    dtype = np.dtype(types[spec["componentType"]])
    width = {"VEC3": 3, "VEC2": 2, "SCALAR": 1}[kind]
    view = spec["bufferView"]
    stride = doc["bufferViews"][view].get("byteStride", width * dtype.itemsize)
    return np.ndarray((spec["count"], width), dtype, _view(doc, data, view),
                      spec.get("byteOffset", 0), (stride, dtype.itemsize))


def _texture(doc, data, material):
    pbr = doc["materials"][material]["pbrMetallicRoughness"]
    info = pbr["baseColorTexture"]
    if info.get("texCoord", 0) != 0 or "extensions" in info:
        raise ValueError("只支持无变换的 TEXCOORD_0 纹理。")
    source = doc["textures"][info["index"]]["source"]
    raw = _view(doc, data, doc["images"][source]["bufferView"])
    bgr = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError("GLB 纹理解码失败。")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def load_mesh(path: Path) -> Mesh:
    doc, data = _chunks(path)
    nodes = doc["nodes"]
    if (len(nodes) != 1 or nodes[0].get("mesh") != 0 or len(doc["meshes"]) != 1
            or set(nodes[0]) & {"matrix", "translation", "rotation", "scale", "skin"}):
        raise ValueError("当前仅支持单节点、已应用坐标变换的 OpenMVS GLB。")

    parts = doc["meshes"][0]["primitives"]
    material = parts[0]["material"]
    vertices, triangles, uv = [], [], []
    offset = 0
    for part in parts:
        if part.get("mode", 4) != 4 or part["material"] != material:
            raise ValueError("需要使用同一材质的三角形网格。")
        attrs = part["attributes"]
        xyz = _array(doc, data, attrs["POSITION"], "VEC3")
        coords = _array(doc, data, attrs["TEXCOORD_0"], "VEC2")
        faces = _array(doc, data, part["indices"], "SCALAR").reshape(-1, 3)
        if len(coords) != len(xyz) or not len(faces) or faces.max() >= len(xyz):
            raise ValueError("网格索引或纹理坐标数量异常。")
        vertices.append(xyz)
        uv.append(coords)
        # Each primitive has its own local vertex numbering, even with one material.
        triangles.append(faces.astype(np.uint32) + offset)
        offset += len(xyz)
    xyz, coords = np.vstack(vertices), np.vstack(uv)
    if not np.isfinite(xyz).all() or not np.isfinite(coords).all():
        raise ValueError("GLB 坐标含有无效值。")
    return Mesh(xyz, np.vstack(triangles), coords, _texture(doc, data, material))
