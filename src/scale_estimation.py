"""Cumulative camera-path scale fitting and optional trajectory diagnostics."""

import math
from dataclasses import dataclass

import numpy as np

from .colmap_io import make_image_pose
from .distance_io import match_distances


@dataclass(frozen=True)
class ScaleFitOptions:
    filter_position_outliers: bool = True
    max_step_ratio: float = 10.0
    max_relative_rmse: float = 0.05


def _ordered_samples(images, distances):
    if isinstance(images, dict):
        images = [make_image_pose(pose["image_id"], pose["camera_id"], name,
                                  pose["qvec"], pose["tvec"])
                  for name, pose in images.items()]
    samples = list(match_distances(images, distances))
    samples.sort(key=lambda pair: (pair[1], pair[0].name))
    return samples


def _fit(samples, unused):
    if len(samples) < 2:
        raise ValueError("At least two registered front cameras with distances are required")
    centers = np.array([image.center for image, _ in samples])
    readings = np.array([distance for _, distance in samples])
    model_path = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(centers, axis=0), axis=1))]
    meter_path = readings - readings[0]
    if model_path[-1] <= 1e-12 or meter_path[-1] <= 0:
        raise ValueError("Camera trajectory and distance range must both be nonzero")
    scale = float(np.dot(model_path, meter_path) / np.dot(model_path, model_path))
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("Estimated scale must be finite and > 0")
    residuals = scale * model_path - meter_path
    return scale, {
        "scale_meters_per_model_unit": scale,
        "matched_images": len(samples),
        "unused_distance_records": unused,
        "first_image": samples[0][0].name, "last_image": samples[-1][0].name,
        "first_distance_m": float(readings[0]), "last_distance_m": float(readings[-1]),
        "model_path_length": float(model_path[-1]),
        "distance_span_m": float(meter_path[-1]),
        "fit_rmse_m": float(np.sqrt(np.mean(residuals ** 2))),
        "fit_max_abs_error_m": float(np.max(np.abs(residuals))),
        "method": "least_squares_cumulative_camera_path_chords",
    }


def fit_path_scale(images, distances):
    """Original transformZ fit using all registered images, without extra filtering."""
    samples = _ordered_samples(images, distances)
    return _fit(samples, len(distances) - len(samples))


def _position_outliers(samples, max_step_ratio):
    """Find isolated spikes in model units per meter, independent of turn angle."""
    excluded = np.zeros(len(samples), dtype=bool)
    if len(samples) < 5:
        return excluded
    steps = np.diff([distance for _, distance in samples])
    chords = np.linalg.norm(np.diff([image.center for image, _ in samples], axis=0), axis=1)
    valid = (steps > 0) & (chords > 0)
    if valid.sum() < 3:
        return excluded
    typical = np.median(chords[valid] / steps[valid])
    limit = typical * max_step_ratio
    large = (steps > 0) & (chords > limit * steps)
    excluded[0] = large[0] and not large[1]
    excluded[-1] = large[-1] and not large[-2]
    for i in np.flatnonzero(large[:-1] & large[1:]) + 1:
        # Require that skipping this pose restores a plausible local step.
        bridge = np.linalg.norm(samples[i + 1][0].center - samples[i - 1][0].center)
        excluded[i] = bridge <= limit * (steps[i - 1] + steps[i])
    return excluded


def estimate_metric_scale(images, distances, *, options=ScaleFitOptions()):
    """Diagnostic fit. Return the anchor names needed to verify the same trajectory."""
    if (not np.isfinite([options.max_step_ratio, options.max_relative_rmse]).all()
            or options.max_step_ratio <= 1 or options.max_relative_rmse <= 0):
        raise ValueError("Invalid metric scale fit thresholds")
    samples = _ordered_samples(images, distances)
    unused = len(distances) - len(samples)
    scale, original = _fit(samples, unused)
    fit, excluded = samples, []
    if options.filter_position_outliers:
        mask = _position_outliers(samples, options.max_step_ratio)
        fit = [row for row, skip in zip(samples, mask) if not skip]
        excluded = [{"image_id": image.image_id, "name": image.name}
                    for (image, _), skip in zip(samples, mask) if skip]
    report = original.copy()
    if excluded:
        scale, report = _fit(fit, unused)
    if report["fit_rmse_m"] > options.max_relative_rmse * report["distance_span_m"]:
        raise ValueError("Metric scale fit is unreliable: excessive cumulative distance residuals")
    report.update(matched_images=len(samples), fit_images=len(fit), unfiltered_fit=original,
                  excluded_pose_outliers=excluded, fit_image_names=[image.name for image, _ in fit],
                  fit_quality_passed=True)
    return scale, report
