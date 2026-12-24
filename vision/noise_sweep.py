"""Repeat paired noise trials on the same wrist exposures, without moving the robot."""

import argparse
import csv
from collections import Counter
from pathlib import Path

import numpy as np

from gland_cell import PICK, TYPES, estimate
from sensor_noise import PROFILES, perturb
from vision.capture_angles import CACHE, capture
from wrist_camera import CameraFrame
from wrist_inspection import inspect_wrist


def read(kind, angle):
    with np.load(CACHE / f"{kind}_{angle}.npz") as z:
        return CameraFrame(**dict(z))


def localized(result, hole):
    # A generic REVIEW (e.g. alignment failure) is not a pit detection.
    if not result.bbox or result.reason != "small_recess":
        return False
    x, y, r, b = result.bbox
    if max(r - x + 1, b - y + 1) > 10:
        return False
    return bool(np.any(hole[y : b + 1, x : r + 1]))


def run(repeats, seed):
    dest = Path("outputs/noise")
    stats = {}
    with (dest / "trials.csv").open("w", newline="", encoding="utf8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "mode",
                "filter",
                "mesh",
                "angle",
                "seed",
                "route",
                "reason",
                "area_mm2",
                "pixels",
                "bbox",
                "localized",
            ]
        )
        for angle in range(0, 360, 10):
            frames = {k: read(k, angle) for k in TYPES}
            # Matched depth difference is used only after inference for scoring.
            hole = (frames["uncertain"].depth_m - frames["good"].depth_m) > 0.001
            assert 1 <= hole.sum() <= 15, (angle, hole.sum())
            for mode in PROFILES:
                for trial in range(1 if mode == "ideal" else repeats):
                    noise_seed = seed + 10000 * angle + trial
                    for k, clean in frames.items():
                        f = perturb(clean, mode, noise_seed)
                        yaw = estimate(f, PICK)
                        for denoise in [False] if mode == "ideal" else [False, True]:
                            res = inspect_wrist(f, PICK, yaw, denoise=denoise)
                            hit = int(localized(res, hole)) if k == "uncertain" else 0
                            key = (mode, "spatial" if denoise else "raw", k)
                            stats.setdefault(key, Counter()).update([res.route])
                            stats[key]["localized"] += hit
                            stats[key]["unreliable"] += int(
                                res.reason in ("alignment", "coverage", "out_of_view")
                            )
                            writer.writerow(
                                [
                                    *key,
                                    angle,
                                    noise_seed,
                                    res.route,
                                    res.reason,
                                    res.area_mm2,
                                    res.samples,
                                    res.bbox,
                                    hit,
                                ]
                            )
            if angle % 60 == 0:
                print("angle", angle, flush=True)
    with (dest / "summary.csv").open("w", newline="", encoding="utf8") as stream:
        writer = csv.writer(stream)
        fields = ["pass", "review", "reject", "localized", "unreliable"]
        writer.writerow(["mode", "filter", "mesh", *fields])
        for key, c in stats.items():
            row = [*key, *(c[f] for f in fields)]
            print(*row)
            writer.writerow(row)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cached", action="store_true")
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--seed", type=int, default=2026)
    args = parser.parse_args()
    if not 1 <= args.repeats <= 10000:
        parser.error("Use 1 to 10000 repeats")
    if not args.cached:
        capture()
    run(args.repeats, args.seed)
