"""Metric depth inspection of a horizontal cable gland at the indexed pick station."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Inspection:
    route: str
    reason: str
    area_mm2: float
    samples: int
    bbox: tuple[int, ...] = ()


def inspect_wrist(frame, station, yaw, belt_z=0.130, *, denoise=False):
    """Use only camera measurements + calibration, never part ID or simulator mesh."""
    # Express the point cloud in the part's axial and transverse directions (mm).
    rot = frame.T_world_optical[:3, :3]
    origin = frame.T_world_optical[:3, 3]
    K = frame.K
    ref = rot.T @ (np.array([*station, belt_z + 0.025]) - origin)
    if ref[2] <= 0:
        return Inspection("review", "out_of_view", 0.0, 0)
    u, v, _ = (K @ ref) / ref[2]
    radius = int(np.ceil(0.045 * K[0, 0] / ref[2]))
    h, w = frame.depth_m.shape
    y, x = np.mgrid[
        max(0, int(v) - radius) : min(h, int(v) + radius),
        max(0, int(u) - radius) : min(w, int(u) + radius),
    ]
    depth = frame.depth_m[y, x]
    valid = np.isfinite(depth) & (depth > 0.01) & (depth < 1.0)
    x, y, z = x[valid], y[valid], depth[valid]
    cloud = np.stack([(x - K[0, 2]) * z / K[0, 0], (y - K[1, 2]) * z / K[1, 1], z], axis=1)
    dx, dy, height = ((cloud @ rot.T + origin - [*station, belt_z]) * 1000).T
    c, s = np.cos(yaw), np.sin(yaw)
    a, b = dx * c + dy * s, dy * c - dx * s
    # 30 mm across flats; the top two faces meet at a 120° ridge.
    residual = (60 - np.abs(b)) / np.sqrt(3) - height
    sides = []
    for direction in (-1, 1):
        region = (direction * a > 4) & (direction * a < 18) & (np.abs(b) < 12.5) & (height > 8)
        if region.sum() < 400:
            return Inspection("review", "coverage", 0.0, int(region.sum()))
        sides.append((np.mean(np.abs(residual[region]) < 0.6), region))
    score, region = max(sides, key=lambda pair: pair[0])
    if score < 0.66 or abs(sides[0][0] - sides[1][0]) < 0.16:
        return Inspection("review", "alignment", 0.0, int(region.sum()))
    if denoise:
        # Remove shared bias and suppress isolated excursions. The smallest
        # visible pit can occupy just two pixels in the clean depth map.
        residual -= np.median(residual[region])
    deep = region & (residual > 1.0)
    if denoise and deep.any():
        strong = region & (residual > 2.0)
        image = np.zeros(frame.depth_m.shape, dtype=np.uint8)
        image[y[deep], x[deep]] = 1
        pad = np.pad(image, 1)
        count = sum(pad[y + i, x + j] for i in range(3) for j in range(3))
        deep &= (count >= 3) | (strong & (count >= 2))
    area = round(float(np.sum((1000 * z[deep] / K[0, 0]) ** 2)), 2)
    n = int(deep.sum())
    rect = ()
    if n:
        rect = (int(x[deep].min()), int(y[deep].min()), int(x[deep].max()), int(y[deep].max()))
    if area >= 10:
        return Inspection("reject", "large_recess", area, n, rect)
    if n:
        return Inspection("review", "small_recess", area, n, rect)
    return Inspection("pass", "clear_face", area, n)
