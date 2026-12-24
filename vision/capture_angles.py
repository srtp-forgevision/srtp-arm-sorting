"""Capture matched clean poses once for paired noise experiments."""

import math
from pathlib import Path

import mujoco as mj
import numpy as np

from gland_cell import PICK, TYPES, Cell

CACHE = Path("outputs/noise/frames")


def capture():
    CACHE.mkdir(exist_ok=True, parents=True)
    cell = Cell(7, 1)
    try:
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
                np.savez_compressed(CACHE / f"{name}_{angle}.npz", **vars(frame))
            print(name, flush=True)
    finally:
        cell.close()


if __name__ == "__main__":
    capture()
