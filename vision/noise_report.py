"""Build a portable local HTML report with RGB frames and matched trial statistics."""

import base64
import csv
import json
from pathlib import Path

from gland_cell import PICK, TYPES, estimate
from sensor_noise import PROFILES, perturb
from vision.noise_sweep import read
from wrist_camera import rgb_png
from wrist_inspection import inspect_wrist


def build():
    dest = Path("outputs/noise")
    with (dest / "summary.csv").open(encoding="utf8") as stream:
        summary = list(csv.DictReader(stream))
    with (dest / "trials.csv").open(encoding="utf8") as stream:
        seed = int(next(csv.DictReader(stream))["seed"])
    frames = {}
    for k in TYPES:
        clean = read(k, 0)
        for mode in PROFILES:
            frame = perturb(clean, mode, seed)
            yaw = estimate(frame, PICK)
            # One RGB exposure for both analyses. Only the pixel overlay differs.
            frames[k + mode] = {
                "image": base64.b64encode(rgb_png(frame.rgb)).decode(),
                "raw": vars(inspect_wrist(frame, PICK, yaw)),
                "spatial": vars(inspect_wrist(frame, PICK, yaw, denoise=True)),
            }
    template = Path(__file__).with_name("noise_report.html").read_text(encoding="utf8")
    html = template.replace(
        "__DATA__", json.dumps({"summary": summary, "frames": frames, "seed": seed})
    )
    (dest / "report.html").write_text(html, encoding="utf8")


if __name__ == "__main__":
    build()
