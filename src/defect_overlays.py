"""Pixel masks for distance-based labels and drawing on camera images."""

import cv2
import numpy as np
from PIL import ImageDraw

from .annotations import valid_polygon


def read_contour(defect, size):
    # Exported polygons may end on the outer image edge (e.g. y == height).
    points = np.asarray(defect["size"]["contour"])
    if (points.ndim != 2 or points.shape[1] != 2 or points.dtype.kind not in "iu"
            or (points < 0).any() or (points > size).any()
            or not valid_polygon(tuple(map(tuple, points.tolist())))):
        raise ValueError(f"缺陷轮廓无效：{defect['uuid']}")
    return points.astype(np.int32)


def contour_hits(defects, size, pixels, *, rectify=None):
    """Yield each region and its point mask, retaining overlapping memberships."""
    mask = np.zeros(size[::-1], dtype=np.uint8)
    for defect in defects:
        contour = read_contour(defect, size)
        if rectify is not None:
            contour = rectify(contour)
        mask.fill(0)
        cv2.fillPoly(mask, [contour], 1)
        inside = mask[pixels[:, 1], pixels[:, 0]].astype(bool)
        region = {key: defect[key] for key in ("uuid", "fault_type", "score")}
        yield region, contour, inside, cv2.countNonZero(mask)


def draw_contour(image, contour, *, border=False):
    draw = ImageDraw.Draw(image)
    points = np.asarray(contour).ravel().tolist()
    if border:
        draw.polygon(points, outline="black", width=6)
    draw.polygon(points, outline="#00ff99", width=4)


def draw_points(image, pixels, radius=3):
    draw = ImageDraw.Draw(image)
    for x, y in pixels.tolist():
        draw.ellipse((x - radius, y - radius, x + radius, y + radius), fill="#ff3030", outline="black")
