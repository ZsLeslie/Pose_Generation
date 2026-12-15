"""CPU rendering of synchronized RGB mesh and laser previews."""

import cv2
import numpy as np

BACKGROUND = (19, 28, 39)
HIGHLIGHT = (255, 58, 50)


def render_mesh(mesh, mapper, view, size):
    width, height = size
    y, x = np.mgrid[:height, :width].astype(np.float32)
    right, down, forward = view.basis()
    f = view.focal(height)
    directions = (forward + ((x + 0.5 - width / 2) / f)[..., None] * right
                  + ((y + 0.5 - height / 2) / f)[..., None] * down)
    hit = mapper.cast(view.eye, directions.astype(np.float32))
    valid = np.isfinite(hit["t_hit"].numpy())
    face_ids = hit["primitive_ids"].numpy()[valid]
    # Interpolate UVs within each hit triangle, using the same surface as picking.
    weights = hit["primitive_uvs"].numpy()[valid]
    faces = mesh.triangles[face_ids]
    a = mesh.uv[faces[:, 0]]
    uv = (a + weights[:, :1] * (mesh.uv[faces[:, 1]] - a)
          + weights[:, 1:] * (mesh.uv[faces[:, 2]] - a))
    pixels = np.zeros((height, width, 2), np.float32)
    pixels[valid] = uv * mesh.texture.shape[1::-1] - 0.5
    rgb = cv2.remap(mesh.texture, pixels, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    rgb[~valid] = BACKGROUND
    return rgb, valid


def overlay(rgb, valid, view, matches):
    """Show the saved outlines only in the camera view in which they were drawn."""
    result = rgb.copy()
    size = rgb.shape[1::-1]
    for match in matches:
        region = match.region
        if region.view != view:
            continue
        xy = np.rint(view.to_screen(region.polygon, size)).astype(np.int32)
        mask = cv2.fillPoly(np.zeros(valid.shape, np.uint8), [xy], 1)
        area = valid & mask.astype(bool)
        result[area] = result[area] * 0.70 + np.array([255, 193, 48]) * 0.30
        cv2.polylines(result, [xy], True, (255, 204, 70), 2, cv2.LINE_AA)
    return result


def render_laser(mapper, colors, view, size, selected):
    width, height = size
    bounds = view.to_plane([(0, 0), size], size).ravel()
    ids, uv, z = view.project(mapper.points, bounds)
    x, y = view.to_screen(uv, size).astype(int).T
    # Far to near, so that the closest measured point owns each pixel.
    order = np.argsort(z)[::-1]
    index = np.full((height, width), -1, dtype=np.int32)
    index[y[order].clip(0, height - 1), x[order].clip(0, width - 1)] = ids[order]
    present = index >= 0
    rgb = np.full((height, width, 3), BACKGROUND, np.uint8)
    # Brightness enhancement is preview-only. Keep original gray levels in exports.
    rgb[present] = 65 + (colors[index[present]].astype(np.float32) * 0.74)
    rgb = cv2.dilate(rgb, np.ones((3, 3), np.uint8))
    marked = present & selected[index]
    rgb[cv2.dilate(marked.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0] = HIGHLIGHT
    return rgb
