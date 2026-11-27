"""Indexed dual-conveyor sorting cell with a wrist RGB-D camera."""
import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import time

import mujoco
import numpy as np

from panda_kinematics import arm_pose
from wrist_camera import WristCamera, camera_server

ROOT = Path(__file__).resolve().parent
PERIOD = 18.0
FEED_X = -0.475
OPEN = 255.0
ROLLER_SPEED = 9.0


@dataclass
class Part:
    body: int
    geom: int
    joint: int
    slot: int
    serial: int = 0
    state: str = "spare"
    release_x: float = 0.0


class SortingCell:
    def __init__(self, model, data, camera, limit=None):
        self.m, self.d, self.camera = model, data, camera
        self.limit = limit
        self.dt = model.opt.timestep
        self.arm = [model.actuator(f"panda_actuator{i}").id for i in range(1, 8)]
        self.joints = [model.joint(f"panda_joint{i}").qposadr[0] for i in range(1, 8)]
        self.gripper = model.actuator("panda_actuator8").id
        self.feed = [i for i in range(model.nu) if model.actuator(i).name.startswith("feed_motor")]
        self.rear = [i for i in range(model.nu) if model.actuator(i).name.startswith("return_motor")]
        self.feed_geoms = {i for i in range(model.ngeom) if model.geom(i).name.startswith("feed_drum")}
        self.rear_geoms = {i for i in range(model.ngeom) if model.geom(i).name.startswith("return_drum")}
        self.fingers = {model.body(f"panda_{s}_finger").id for s in ("left", "right")}
        self.parts = [Part(model.body(f"part{i}").id, model.geom(f"parcel{i}").id,
                           model.joint(f"part_free{i}").id, i) for i in range(3)]
        self.fed = self.sorted = self.passed = 0
        self.next_feed = 0.5
        self.phase = "waiting"
        self.latest_frame = None
        self.high = arm_pose(model, .50, .385)
        self.low = arm_pose(model, .50, .190)
        self.high[0] = self.low[0] = -math.pi/2
        self.rear_high, self.rear_low = self.high.copy(), self.low.copy()
        self.rear_high[0] = self.rear_low[0] = math.pi/2
        data.qpos[self.joints] = self.high
        for n in (1, 2):
            data.joint(f"panda_finger_joint{n}").qpos[:] = .04
        data.ctrl[self.arm] = self.high
        data.ctrl[self.gripper] = OPEN
        data.ctrl[self.feed] = data.ctrl[self.rear] = ROLLER_SPEED
        mujoco.mj_forward(model, data)

    def contacts(self, part):
        other = set()
        for c in self.d.contact:
            if c.geom1 == part.geom:
                other.add(c.geom2)
            elif c.geom2 == part.geom:
                other.add(c.geom1)
        return other

    def relocate(self, part, xyz, visible):
        m, d = self.m, self.d
        q = m.jnt_qposadr[part.joint]
        v = m.jnt_dofadr[part.joint]
        d.qpos[q:q+7] = [*xyz, 1, 0, 0, 0]
        d.qvel[v:v+6] = 0
        d.qacc_warmstart[v:v+6] = 0
        m.geom_rgba[part.geom, 3] = float(visible)
        mujoco.mj_forward(m, d)

    def step(self):
        d = self.d
        if d.time + 1e-9 >= self.next_feed and (self.limit is None or self.fed < self.limit):
            spare = next((p for p in self.parts if p.state == "spare"), None)
            if spare is None:
                raise RuntimeError("No free feeder slot; a part failed to leave its conveyor.")
            # Serial numbers identify individual parts as their bodies are recycled.
            self.fed += 1
            spare.serial, spare.state = self.fed, "incoming"
            self.relocate(spare, [FEED_X, -.50, .192], True)
            self.next_feed += PERIOD
        mujoco.mj_step(self.m, d)
        for part in self.parts:
            if part.state == "pass_through" and d.xpos[part.body, 0] >= .59:
                self.passed += 1
                self.relocate(part, [-1.7+.10*part.slot, 2, -.374], False)
                part.state = "spare"
            if part.state != "outgoing":
                continue
            x, y, _ = d.xpos[part.body]
            if x <= -.57:
                geoms = self.contacts(part)
                if abs(y - .50) > .11 or not (geoms & self.rear_geoms):
                    raise RuntimeError(f"Part {part.serial} left the rear rollers unexpectedly.")
                self.sorted += 1
                print(f"OUT {part.serial} | rear travel {x-part.release_x:+.3f} m | t={d.time:.2f}", flush=True)
                self.relocate(part, [-1.7+.10*part.slot, 2, -.374], False)
                part.state = "spare"

    def move(self, phase, seconds, pose, opening):
        self.phase = phase
        start = self.d.ctrl[self.arm].copy()
        grip = self.d.ctrl[self.gripper]
        ticks = round(seconds/self.dt)
        for tick in range(1, ticks+1):
            u = tick/ticks
            u = u**3 * (10-15*u+6*u*u)
            self.d.ctrl[self.arm] = start + u*(pose-start)
            self.d.ctrl[self.gripper] = grip + u*(opening-grip)
            self.step()
            yield

    def require(self, condition, part, explanation):
        if not condition:
            xyz = np.round(self.d.xpos[part.body], 4)
            raise RuntimeError(f"Part {part.serial}, {self.phase}, t={self.d.time:.2f}, xyz={xyz}: {explanation}")

    def run(self):
        d = self.d
        while self.limit is None or self.sorted < self.limit:
            self.phase = "waiting"
            self.step()
            yield
            if self.limit and d.time > PERIOD*(self.limit+1)+14:
                raise RuntimeError(f"Check timed out: fed={self.fed} sorted={self.sorted}")
            distance = float(d.sensor("station_eye").data[0])
            if not .06 < distance < .17:
                continue
            waiting = [p for p in self.parts if p.state == "incoming"]
            if not waiting:
                continue
            part = min(waiting, key=lambda p:p.serial)
            d.ctrl[self.feed] = 0
            yield from self.move("inspect", .42, self.high, OPEN)
            self.latest_frame = self.camera.capture(d)
            count = self.latest_frame.orange_pixels_at(np.array([0, -.50, .21]))
            if count < 100:
                part.state = "pass_through"
                d.ctrl[self.feed] = ROLLER_SPEED
                print(f"PASS THROUGH {part.serial} | orange {count} px", flush=True)
                continue
            x_pick = d.xpos[part.body, 0]
            self.require(x_pick-FEED_X > .43 and bool(self.contacts(part) & self.feed_geoms),
                         part, "part was not indexed on front rollers")
            part.state = "handling"
            yield from self.move("approach", 1.20, self.low, OPEN)
            yield from self.move("grasp", .95, self.low, 0)
            yield from self.move("lift", 1.22, self.high, 0)
            yield from self.move("hold", .42, self.high, 0)
            yaw = d.qpos[self.joints[0]]
            d.ctrl[self.feed] = ROLLER_SPEED
            min_clearance = 1.0
            for _ in self.move("turn", 3.35, self.rear_high, 0):
                contact_bodies = {self.m.geom_bodyid[g] for g in self.contacts(part)}
                self.require(self.fingers <= contact_bodies, part, "lost two-finger grasp")
                min_clearance = min(min_clearance, d.xpos[part.body, 2]-.025-.160)
                yield
            yield from self.move("align_rear", .60, self.rear_high, 0)
            turn = math.degrees(d.qpos[self.joints[0]]-yaw)
            self.require(abs(turn-180)<.5 and min_clearance>.14, part, "carry verification failed")
            yield from self.move("lower", 1.25, self.rear_low, 0)
            yield from self.move("place", .30, self.rear_low, 0)
            part.release_x = d.xpos[part.body,0]
            yield from self.move("release", .62, self.rear_low, OPEN)
            yield from self.move("retract", .98, self.rear_high, OPEN)
            contacts = self.contacts(part)
            self.require(bool(contacts & self.rear_geoms) and not any(self.m.geom_bodyid[g] in self.fingers for g in contacts)
                         and d.xpos[part.body,0] < part.release_x-.06, part, "rear line failed to take part")
            part.state = "outgoing"
            print(f"SORT {part.serial} | feed travel {x_pick-FEED_X:+.3f} m | orange {count} px | "
                  f"base {turn:.2f} deg | clearance {min_clearance:.3f} m", flush=True)
            yield from self.move("return_home", 2.95, self.high, OPEN)
            yield from self.move("ready", .45, self.high, OPEN)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", type=int, nargs="?", const=3, metavar="N", help="verify N complete parts, default 3")
    parser.add_argument("--port", type=int, default=8765, help="local camera HTTP port")
    args = parser.parse_args()
    if args.check is not None and args.check < 1:
        parser.error("--check requires a positive part count")
    if not 0 <= args.port <= 65535:
        parser.error("--port must be between 0 and 65535")
    model = mujoco.MjModel.from_xml_path(str(ROOT/"sorting_cell.xml"))
    data = mujoco.MjData(model)
    camera = WristCamera(model)
    try:
        cell = SortingCell(model, data, camera, args.check)
        if args.check:
            for _ in cell.run():
                pass
            print(f"PASS | {cell.sorted}/{args.check} parts reached rear outlet", flush=True)
            return
        from mujoco import viewer
        with camera_server(cell, args.port) as url, viewer.launch_passive(
                model, data, show_left_ui=False, show_right_ui=False) as window:
            with window.lock():
                window.opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 0
                window.cam.azimuth, window.cam.elevation = 137, -30
                window.cam.distance = 2.32
                window.cam.lookat[:] = [0, 0, .12]
            print(f"Wrist RGB-D: {url}", flush=True)
            start = time.perf_counter()
            for tick, _ in enumerate(cell.run()):
                if tick % 50 == 0:
                    cell.latest_frame = camera.capture(data)
                if tick % 8 == 0:
                    if not window.is_running():
                        return
                    window.sync()
                    time.sleep(max(0, start+data.time-time.perf_counter()))
    finally:
        camera.close()


if __name__ == "__main__":
    main()
