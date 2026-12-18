"""Map front polygons with OpenMVS depth or project directly into raw left images."""

import argparse
import json
import struct
import tempfile
from pathlib import Path

import cv2
import numpy as np
from matplotlib.path import Path as Polygon

from src import PROJECT_ROOT
from src.annotations import read_annotation
from src.colmap_io import read_exact, read_front_poses
from src.geometry import validate_transform
from src.laser_ply import timestamp_from_name
from src.pointcloud import write_ply


def load_camera(model, image_name, image_size):
    poses, _ = read_front_poses(model, name_pattern="*")
    matches = [pose for pose in poses if Path(pose.name).name == image_name]
    if len(matches) != 1:
        raise ValueError(f"模型中找不到唯一对应的相机位姿：{image_name}")
    pose = matches[0]
    with (model / "cameras.bin").open("rb") as stream:
        count, = struct.unpack("<Q", read_exact(stream, 8))
        for _ in range(count):
            camera_id, kind, width, height = struct.unpack("<iiQQ", read_exact(stream, 24))
            if kind == 1:  # COLMAP PINHOLE
                fx, fy, cx, cy = struct.unpack("<4d", read_exact(stream, 32))
            elif kind == 0:  # SIMPLE_PINHOLE
                fx, cx, cy = struct.unpack("<3d", read_exact(stream, 24))
                fy = fx
            else:
                raise ValueError("请使用去畸变的 PINHOLE 或 SIMPLE_PINHOLE 相机模型。")
            if camera_id == pose.camera_id:
                if (width, height) != image_size:
                    raise ValueError(f"标注尺寸 {image_size} 与模型尺寸 {(width, height)} 不一致。")
                return pose, np.array([fx, fy]), np.array([cx, cy])
    raise ValueError(f"缺少相机 {pose.camera_id} 的内参。")


def load_left_camera(poses_path, intrinsics_path, image_name, image_size):
    document = json.loads(poses_path.read_text(encoding="utf-8-sig"))
    if document["metadata"]["length_unit"] != "m":
        raise ValueError("左相机位姿必须使用米制坐标。")
    frames = document["frames"]
    if not frames:
        raise ValueError("位姿文件中没有可用的相机帧。")
    timestamp = timestamp_from_name(image_name)
    offsets = [round(abs(timestamp_from_name(f["front_image_name"]) - timestamp) * 1000, 3)
               for f in frames]
    delta_ms = min(offsets)
    if delta_ms > 50 or offsets.count(delta_ms) != 1:
        raise ValueError(f"{image_name} 在 50 毫秒内没有唯一的最近位姿，最小时间差 {delta_ms} ms。")
    frame = frames[offsets.index(delta_ms)]
    transform = validate_transform(frame["poses"]["left"]["camera_from_world"], "left.camera_from_world")

    if not intrinsics_path.is_file():
        raise FileNotFoundError(intrinsics_path)
    storage = cv2.FileStorage(str(intrinsics_path), cv2.FILE_STORAGE_READ)
    try:
        size = tuple(int(storage.getNode(key).real()) for key in ("image_width", "image_height"))
        matrix = storage.getNode("camera_matrix").mat()
        distortion = storage.getNode("distortion_coefficients").mat()
    finally:
        storage.release()
    if size != image_size:
        raise ValueError(f"标注尺寸 {image_size} 与左相机标定尺寸 {size} 不一致。")
    if matrix is None or matrix.shape != (3, 3) or distortion is None:
        raise ValueError("左相机标定文件缺少有效的相机矩阵或畸变参数。")
    return transform, matrix, distortion, frame["front_image_name"], delta_ms


def map_left_regions(regions, laser, image_size, transform, matrix, distortion):
    camera = laser @ transform[:3, :3].T + transform[:3, 3]
    ids = np.flatnonzero(camera[:, 2] > 0)
    xy = np.empty((0, 2))
    if len(ids):
        # OpenCV uses the same zero-based pixel centers as annotate.py.
        projected, _ = cv2.projectPoints(camera[ids], np.zeros(3), np.zeros(3), matrix, distortion)
        xy = projected.reshape(-1, 2)
        # Calibration flips the raw left image horizontally (FLIP_LEFT).
        # Return the distorted pixel to the original image used by annotate.py.
        xy[:, 0] = image_size[0] - 1 - xy[:, 0]
        in_frame = ((xy >= 0) & (xy < image_size)).all(axis=1)
        ids, xy = ids[in_frame], xy[in_frame]
    selected = np.zeros(len(ids), dtype=bool)
    results = []
    for region in regions:
        inside = Polygon(region.points).contains_points(xy)
        selected |= inside
        results.append({
            "label": region.label, "depth_point_count": 0,
            "projected_laser_count": int(inside.sum()), "matched_laser_count": int(inside.sum()),
            "laser_vertex_indices_zero_based": ids[inside].tolist(),
            "median_abs_depth_difference_m": None,
        })
    return ids[selected], results


def load_laser(path):
    """Read the ASCII XYZ/RGB PLY produced by src.pointcloud.write_ply."""
    with path.open("rb") as stream:
        if stream.readline().strip() != b"ply" or stream.readline().strip() != b"format ascii 1.0":
            raise ValueError("请输入本项目拼接生成的 ASCII PLY。")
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


def load_depth(path, scale):
    raw = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if raw is None or raw.ndim != 2 or raw.dtype != np.uint16:
        raise ValueError(f"需要单通道 16 位深度图：{path}")
    depth = raw.astype(np.float64) / scale
    # Reject isolated depth spikes. Keep the actual measurement at each accepted pixel.
    padded = np.pad(depth, 1)
    height, width = depth.shape
    support = np.zeros_like(raw, dtype=np.uint8)
    for dy in range(3):
        for dx in range(3):
            neighbor = padded[dy:dy + height, dx:dx + width]
            support += (neighbor > 0) & (np.abs(neighbor - depth) <= 0.10)
    depth[support < 3] = 0  # self and at least two consistent neighbors
    return depth


def project_laser(points, pose, focal, principal, image_size):
    camera = (points - pose.center) @ pose.camera_from_world[:3, :3].T
    ids = np.flatnonzero(camera[:, 2] > 0)
    z = camera[ids, 2]
    # COLMAP uses pixel centers at 0.5, while the annotation tool indexes from 0.
    xy = camera[ids, :2] / z[:, None] * focal + principal
    visible = ((xy >= 0) & (xy < image_size)).all(axis=1)
    return ids[visible], xy[visible], z[visible]


def map_regions(regions, depth, camera, image_size, laser, tolerance):
    pose, focal, principal = camera
    scale = np.array(image_size) / np.array(depth.shape[::-1])
    if not np.isclose(scale[0], scale[1], rtol=0.002):
        raise ValueError("深度图和标注图的宽高比不一致，请检查裁剪或缩放。")
    ids, xy, z = project_laser(laser, pose, focal, principal, image_size)
    pixels = np.floor(xy / scale).astype(int)
    measured = depth[pixels[:, 1], pixels[:, 0]]
    difference = np.abs(z - measured)
    consistent = (measured > 0) & (difference <= tolerance)

    # Back-project the annotated depth samples independently of laser coverage.
    rows, cols = np.nonzero(depth)
    centers = (np.column_stack([cols, rows]) + 0.5) * scale
    selected_pixels = np.zeros(len(rows), dtype=bool)
    selected_laser = np.zeros(len(ids), dtype=bool)
    results = []
    for region in regions:
        polygon = Polygon(region.points)
        inside = polygon.contains_points(xy - 0.5)
        matched = inside & consistent
        samples = polygon.contains_points(centers - 0.5)
        selected_pixels |= samples
        selected_laser |= matched
        results.append({
            "label": region.label,
            "depth_point_count": int(samples.sum()),
            "projected_laser_count": int(inside.sum()),
            "matched_laser_count": int(matched.sum()),
            "laser_vertex_indices_zero_based": ids[matched].tolist(),
            "median_abs_depth_difference_m": float(np.median(difference[matched])) if matched.any() else None,
        })
    depths = depth[rows[selected_pixels], cols[selected_pixels]]
    local_xy = (centers[selected_pixels] - principal) / focal * depths[:, None]
    local = np.column_stack([local_xy, depths])
    world = local @ pose.camera_from_world[:3, :3] + pose.center
    return ids[selected_laser], world, results


def run(args):
    reference, size, regions = read_annotation(args.annotation)
    if not regions:
        raise ValueError("请先在图片上标注至少一个缺陷。")
    corrected = args.pipeline / "laser_corrected" / "laser.ply"
    laser_path = args.laser or (corrected if corrected.is_file() else args.pipeline / "laser" / "laser.ply")
    output = args.output or args.pipeline.parent / "defects" / reference.stem
    if output.exists():
        raise FileExistsError(f"输出目录已存在，请用 --output 指定新目录：{output}")
    points, colors = load_laser(laser_path)
    if reference.name.lower().startswith("left_"):
        transform, matrix, distortion, front_name, delta_ms = load_left_camera(
            args.poses, args.left_intrinsics, reference.name, size)
        indices, results = map_left_regions(regions, points, size, transform, matrix, distortion)
        world = np.empty((0, 3))
        details = {
            "camera": "left", "method": "direct_projection", "horizontal_flip": True,
            "poses": str(args.poses.resolve()), "intrinsics": str(args.left_intrinsics.resolve()),
            "matched_front_image": front_name, "time_difference_ms": delta_ms,
            "depth": None, "depth_size": None, "depth_scale": None, "depth_tolerance_m": None,
        }
        print(f"Left camera: {front_name} ({delta_ms:g} ms), mirrored horizontal pixels, no occlusion filtering.")
    else:
        if not np.isfinite([args.depth_scale, args.tolerance]).all() or min(args.depth_scale, args.tolerance) <= 0:
            raise ValueError("深度缩放系数和允许的深度差必须是正数。")
        model = args.pipeline / "sparse_metric"
        depth_path = args.depth_dir / (reference.stem + ".png")
        camera = load_camera(model, reference.name, size)
        depth = load_depth(depth_path, args.depth_scale)
        indices, world, results = map_regions(regions, depth, camera, size, points, args.tolerance)
        details = {
            "camera": "front", "method": "depth_consistency", "model": str(model.resolve()),
            "depth": str(depth_path.resolve()), "depth_scale": args.depth_scale,
            "depth_size": depth.shape[::-1], "depth_tolerance_m": args.tolerance,
        }
    report = {
        "image": reference.name, "annotation": str(args.annotation.resolve()),
        "laser": str(laser_path.resolve()), "image_size": size, "laser_point_count": len(points),
        **details,
        "matched_laser_count": len(indices), "depth_point_count": len(world),
        "regions": results,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    # Publish the PLYs and their index report together, only after all writes succeed.
    with tempfile.TemporaryDirectory(dir=output.parent) as temporary:
        staged = Path(temporary) / "result"
        staged.mkdir()
        if len(world):
            write_ply(world, np.broadcast_to([0, 190, 255], world.shape), staged / "defect_depth.ply")
        if len(indices):
            colors[indices] = [255, 0, 0]
            write_ply(points, colors, staged / "laser_marked.ply")
            write_ply(points[indices], colors[indices], staged / "defect_laser.ply")
        (staged / "mapping.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        staged.rename(output)
    print(f"{len(world)} depth samples, {len(indices)} matched laser points. Output: {output}")
    if not len(indices):
        print("No laser points matched. Check camera alignment and laser coverage.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("annotation", type=Path, help="Annotation JSON saved by annotate.py")
    parser.add_argument("--pipeline", type=Path, default=PROJECT_ROOT / "outputs/456/pipeline")
    parser.add_argument("--laser", type=Path, help="Defaults to laser_corrected/laser.ply, then laser/laser.ply")
    parser.add_argument("--poses", type=Path, default=PROJECT_ROOT / "json/poses.json",
                        help="Rig poses for left_ images")
    parser.add_argument("--left-intrinsics", type=Path, default=PROJECT_ROOT / "extrinsics/left_camera_intrinsic.yaml",
                        help="OpenCV calibration YAML for raw left images")
    parser.add_argument("--depth-dir", type=Path, default=PROJECT_ROOT / "depth")
    parser.add_argument("--depth-scale", type=float, default=1000.0)
    parser.add_argument("--tolerance", type=float, default=0.10, help="Maximum camera Z difference in meters")
    parser.add_argument("--output", type=Path, help="New result directory")
    try:
        run(parser.parse_args())
    except (OSError, ValueError, TypeError, KeyError, cv2.error) as error:
        parser.exit(2, f"ERROR: {error}\n")


if __name__ == "__main__":
    main()
