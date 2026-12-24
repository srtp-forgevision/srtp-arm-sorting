"""Render the three meshes at known rotations without running the transport cycle."""

import csv
import math
from collections import Counter
from pathlib import Path

import mujoco as mj

from gland_cell import PICK, TYPES, Cell, estimate
from wrist_camera import rgb_png
from wrist_inspection import inspect_wrist


def sweep(dest):
    expected = {"uncertain": "review", "good": "pass", "defect": "reject"}
    counts = Counter()
    dest.mkdir(exist_ok=True, parents=True)
    cell = Cell(7, 1)
    try:
        with (dest / "wrist.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(
                [
                    "mesh",
                    "yaw_deg",
                    "expected",
                    "predicted",
                    "reason",
                    "area_mm2",
                    "pixels",
                    "bbox_xyxy",
                ]
            )
            for name in TYPES:
                cell.hide(0)
                g = cell.m.geom(name + "00")
                g.matid[0] = cell.m.material("nylon").id
                g.rgba[:] = cell.m.material("nylon").rgba
                joint = cell.d.joint("free00")
                for angle in range(0, 360, 10):
                    half = math.radians(angle) / 2
                    joint.qpos[:] = [*PICK, 0.13, math.cos(half), 0, 0, math.sin(half)]
                    mj.mj_forward(cell.m, cell.d)
                    frame = cell.camera.capture(cell.d)
                    yaw = estimate(frame, PICK)
                    result = inspect_wrist(frame, PICK, yaw)
                    counts[name, result.route] += 1
                    writer.writerow(
                        [
                            name,
                            angle,
                            expected[name],
                            result.route,
                            result.reason,
                            result.area_mm2,
                            result.samples,
                            result.bbox,
                        ]
                    )
                    if angle == 0:
                        (dest / f"{name}.png").write_bytes(rgb_png(frame.rgb))
    finally:
        cell.close()
    print(counts)


if __name__ == "__main__":
    sweep(Path("outputs/vision"))
