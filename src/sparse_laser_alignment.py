"""Joint point-to-plane refinement of a fixed laser mount and a shared range offset."""

import struct
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .colmap_io import read_exact
from .geometry import invert_pose


def _sparse_points(model):
    """Keep tracks observed in at least four images with subpixel reprojection error."""
    path = Path(model) / "points3D.bin"
    points = []
    if path.is_file():
        size = path.stat().st_size
        record = struct.Struct("<Q3d3BdQ")
        with path.open("rb") as stream:
            count, = struct.unpack("<Q", read_exact(stream, 8))
            for _ in range(count):
                row = record.unpack(read_exact(stream, record.size))
                error, observations = row[-2:]
                if observations * 8 > size - stream.tell():
                    raise ValueError(f"Truncated point track in {path}")
                stream.seek(observations * 8, 1)
                if 0 <= error < 1 and observations >= 4:
                    points.append(row[1:4])
    else:
        with path.with_suffix(".txt").open(encoding="utf-8-sig") as stream:
            for line in stream:
                if line.strip() and not line.lstrip().startswith("#"):
                    row = line.split()
                    if len(row) < 8 or len(row) % 2:
                        raise ValueError("Malformed COLMAP points3D.txt record")
                    if 0 <= float(row[7]) < 1 and len(row) >= 16:
                        points.append(list(map(float, row[1:4])))
    if not points or not np.isfinite(points).all():
        raise ValueError("No usable finite COLMAP tracks (need >= 4 views and error < 1 px)")
    return np.asarray(points)


def _plane_step(tree, sparse, nearest, scan_ids, front, mount, params):
    # Estimate the tangent plane from measured neighbors, not sparse landmarks.
    radius, neighbors = tree.query(tree.data[nearest], k=24)
    samples = tree.data[neighbors]
    centers = samples.mean(axis=1)
    delta = samples - centers[:, None]
    values, vectors = np.linalg.eigh(delta.transpose(0, 2, 1) @ delta / 24)
    stable = ((radius[:, -1] < .075) & (values[:, 1] > .005**2)
              & (values[:, 0] < .12 * values[:, 1]))
    if stable.sum() < 24:
        raise ValueError("Insufficient stable laser planes for sparse alignment")
    normals = vectors[stable, :, 0]
    ids = nearest[stable]
    frames = front[scan_ids[ids]]
    # A small mount rotation acts about the laser origin, in front-camera axes.
    n = np.einsum("nji,nj->ni", frames[:, :3, :3], normals)
    v = np.einsum("nji,nj->ni", frames[:, :3, :3], tree.data[ids] - frames[:, :3, 3])
    v -= mount[:3, 3]
    radial = np.sum(n * v, axis=1) / np.linalg.norm(v, axis=1)
    jac = np.c_[n, np.cross(v, n), radial]
    target = np.sum(normals * (sparse[stable] - centers[stable]), axis=1)
    # Robust IRLS with priors on the total correction, including weak tunnel axes.
    prior = np.diag((.10 / np.array([.04, .04, .04, .025, .025, .025, .10]))**2)
    step = np.zeros(7)
    for _ in range(15):
        weights = 1 / np.sqrt(1 + ((jac @ step - target) / .015)**2)
        weighted = jac.T * weights
        step = np.linalg.solve(weighted @ jac + prior, weighted @ target - prior @ params)
    return step, len(target)


def _stats(distance):
    return {"median_m": float(np.median(distance)), "p90_m": float(np.percentile(distance, 90)),
            "within_30mm_fraction": float(np.mean(distance <= .03))}


def align_to_sparse(model, points, poses, initial_mount):
    """Refine before filtering, preserving scan order. Update pose records on success."""
    sparse = _sparse_points(model)
    counts = [p["valid_point_count"] for p in poses]
    if sum(counts) != len(points) or len(points) < 24:
        raise ValueError("Sparse alignment requires unfiltered points in scan order")
    scan_ids = np.repeat(np.arange(len(poses)), counts)
    original = np.array([p["world_from_laser"] for p in poses])
    front = original @ invert_pose(initial_mount)
    # Recover each original beam once. Never accumulate range shifts on corrected points.
    local = np.empty_like(points)
    slices = [slice(end - n, end) for end, n in zip(np.cumsum(counts), counts)]
    for part, h in zip(slices, original):
        local[part] = (points[part] - h[:3, 3]) @ h[:3, :3]
    ranges = np.linalg.norm(local, axis=1)
    if ranges.min() <= 0:
        raise ValueError("Sparse alignment requires positive ranges")

    tree = cKDTree(points)
    distance, nearest = tree.query(sparse)
    # Keep the evaluation set fixed even if associations change or are lost.
    overlap = distance < .15
    if overlap.sum() < 24:
        raise ValueError("Too few COLMAP points within 0.15 m of the laser cloud")
    sparse, distance, nearest = sparse[overlap], distance[overlap], nearest[overlap]
    before = _stats(distance)
    params = np.zeros(7)
    mount = initial_mount.copy()
    history = []
    for _ in range(6):
        active = distance < .15
        step, count = _plane_step(tree, sparse[active], nearest[active], scan_ids, front, mount, params)
        candidate = mount.copy()
        candidate[:3, 3] += step[:3]
        candidate[:3, :3] = Rotation.from_rotvec(step[3:6]).as_matrix() @ mount[:3, :3]
        offset = params[6] + step[6]
        if ranges.min() + offset <= 0:
            raise ValueError("Estimated range offset would produce nonpositive ranges")
        trial = np.empty_like(points)
        for part, h in zip(slices, front @ candidate):
            corrected = local[part] * (1 + offset / ranges[part, None])
            trial[part] = corrected @ h[:3, :3].T + h[:3, 3]
        new_tree = cKDTree(trial)
        new_distance, new_nearest = new_tree.query(sparse)
        if np.minimum(new_distance, .15).mean() >= np.minimum(distance, .15).mean():
            break
        tree, distance, nearest = new_tree, new_distance, new_nearest
        mount = candidate
        params[:3] += step[:3]
        params[3:6] = Rotation.from_matrix(mount[:3, :3] @ initial_mount[:3, :3].T).as_rotvec()
        params[6] = offset
        history.append({"plane_count": count, **_stats(distance)})
        if np.max(np.abs(step)) < 1e-5:
            break

    for pose, h in zip(poses, front @ mount):
        pose["world_from_laser"] = h.tolist()
        pose["laser_from_world"] = invert_pose(h).tolist()
    report = {
        "initial_H_front_from_laser": initial_mount.tolist(),
        "translation_delta_front_m": params[:3].tolist(),
        "rotation_delta_front_rad": params[3:6].tolist(),
        "range_offset_m": float(params[6]), "initial_overlap_count": len(sparse),
        "metric": "COLMAP to nearest unfiltered laser point, initial distance < 0.15 m",
        "before": before, "after": _stats(distance), "accepted_iterations": history,
    }
    return tree.data, mount, report
