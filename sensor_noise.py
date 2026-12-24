"""Reproducible RGB-D stress profiles. Not a calibration of any physical camera."""

from dataclasses import dataclass, replace

import numpy as np
from PIL import Image, ImageFilter


@dataclass(frozen=True)
class Profile:
    sigma_mm: float
    bias_mm: float
    quant_mm: float
    dropout: float
    edge_dropout: float
    mixing: float
    rgb_blur: float
    rgb_noise: float
    exposure: float


PROFILES = {
    "ideal": None,
    "mild": Profile(0.18, 0.05, 0.1, 0.005, 0.04, 0.18, 0.45, 2, 0.025),
    "moderate": Profile(0.4, 0.10, 0.25, 0.02, 0.18, 0.5, 0.85, 5, 0.06),
    "strong": Profile(0.8, 0.20, 0.5, 0.06, 0.40, 0.85, 1.35, 9, 0.12),
}


def perturb(frame, mode, seed):
    """One seeded exposure; keep intrinsic and extrinsic calibration unchanged."""
    p = PROFILES[mode]
    if p is None:
        return frame
    rng = np.random.default_rng(seed)
    z = frame.depth_m.astype(np.float32) * 1000
    # A finite depth footprint blends nearby depths. At large discontinuities
    # prefer invalid readings to interpolating between the belt and the part.
    pad = np.pad(z, 1, mode="edge")
    offsets = np.zeros_like(z)
    gradient = np.zeros_like(z)
    for neighbor in (pad[:-2, 1:-1], pad[2:, 1:-1], pad[1:-1, :-2], pad[1:-1, 2:]):
        delta = neighbor - z
        gradient = np.maximum(gradient, np.abs(delta))
        offsets += np.where(np.abs(delta) < 10, delta, 0)
    z += offsets * (p.mixing / 4)
    z += rng.normal(0, p.bias_mm)
    z += rng.standard_normal(z.shape, dtype=np.float32) * p.sigma_mm
    z = np.rint(z / p.quant_mm) * p.quant_mm
    missing = rng.random(z.shape, dtype=np.float32) < p.dropout + p.edge_dropout * np.clip(
        (gradient - 1) / 4, 0, 1
    )
    z[missing | ~np.isfinite(z) | (frame.depth_m <= 0)] = 0
    rgb = np.array(
        Image.fromarray(frame.rgb).filter(ImageFilter.GaussianBlur(p.rgb_blur)), dtype=np.float32
    )
    rgb *= rng.uniform(1 - p.exposure, 1 + p.exposure)
    rgb += rng.standard_normal(rgb.shape, dtype=np.float32) * p.rgb_noise
    return replace(frame, depth_m=z * 0.001, rgb=np.clip(rgb, 0, 255).astype(np.uint8))
