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

# Station timing and geometry (meters / seconds).
PERIOD = 18.0
FEED_X = -0.475
SPAWN_Z = 0.162
PARK_Z = -0.399
LOW_Z = 0.1745
HIGH_Z = 0.385
ROLLER_TOP_Z = 0.160

# Actuator setpoints.
OPEN = 255.0
ROLLER_SPEED = 9.0


@dataclass
class Part:
    """Tracked part slot in the 3-body simulation pool."""

    body: int
    joint: int
    slot: int
    geoms: frozenset[int]
    vis_geoms: tuple[int, ...]
    vis_matids: tuple[int, ...]
    serial: int = 0
    state: str = "spare"
    release_x: float = 0.0
    last_rear_contact: float = -1.0


class SortingCell:
    """Dual-conveyor Panda workcell controller and physical verifier."""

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
        self.parts = []
        for i in range(3):
            body_id = model.body(f"part{i}").id
            sub_bodies = {bid for bid in range(model.nbody) if model.body_rootid[bid] == body_id}
            geoms = frozenset(gid for gid in range(model.ngeom) if model.geom_bodyid[gid] in sub_bodies)
            vis_geoms = tuple(gid for gid in sorted(geoms) if model.geom_group[gid] == 2)
            vis_matids = tuple(int(model.geom_matid[gid]) for gid in vis_geoms)
            self.parts.append(Part(body_id, model.joint(f"part_free{i}").id, i, geoms, vis_geoms, vis_matids))
        self.fed = self.sorted = self.passed = 0
        self.next_feed = 0.5
        self.phase = "waiting"
        self.latest_frame = None
        self.high = arm_pose(model, 0.50, HIGH_Z)
        self.low = arm_pose(model, 0.50, LOW_Z)
        self.high[0] = self.low[0] = -math.pi / 2
        self.rear_high, self.rear_low = self.high.copy(), self.low.copy()
        self.rear_high[0] = self.rear_low[0] = math.pi / 2
        data.qpos[self.joints] = self.high
        for n in (1, 2):
            data.joint(f"panda_finger_joint{n}").qpos[:] = 0.04
        data.ctrl[self.arm] = self.high
        data.ctrl[self.gripper] = OPEN
        data.ctrl[self.feed] = data.ctrl[self.rear] = ROLLER_SPEED
        mujoco.mj_forward(model, data)
        for part in self.parts:
            self.relocate(part, [-1.7 + 0.10 * part.slot, 2.0, PARK_Z], False)

    def contacts(self, part):
        """Return the set of external geom IDs currently in contact with part."""
        other = set()
        for c in self.d.contact:
            if c.geom1 in part.geoms:
                other.add(c.geom2)
            elif c.geom2 in part.geoms:
                other.add(c.geom1)
        return other

    def relocate(self, part, xyz, visible):
        """Reset a pooled part pose, clear velocity, and toggle visual visibility."""
        m, d = self.m, self.d
        q = m.jnt_qposadr[part.joint]
        v = m.jnt_dofadr[part.joint]
        d.qpos[q:q + 7] = [*xyz, 1, 0, 0, 0]
        d.qvel[v:v + 6] = 0
        d.qacc_warmstart[v:v + 6] = 0
        part.last_rear_contact = -1.0
        for gid, matid in zip(part.vis_geoms, part.vis_matids):
            m.geom_matid[gid] = matid if visible else -1
            m.geom_rgba[gid, 3] = float(visible)
        mujoco.mj_forward(m, d)

    def step(self):
        """Advance physics by one timestep, feed new parts, and recycle exited parts."""
        d = self.d
        if d.time + 1e-9 >= self.next_feed and (self.limit is None or self.fed < self.limit):
            spare = next((p for p in self.parts if p.state == "spare"), None)
            if spare is None:
                raise RuntimeError("No free feeder slot; a part failed to leave its conveyor.")
            # Serial numbers identify individual parts as their bodies are recycled.
            self.fed += 1
            spare.serial, spare.state = self.fed, "incoming"
            self.relocate(spare, [FEED_X, -0.50, SPAWN_Z], True)
            self.next_feed += PERIOD
        mujoco.mj_step(self.m, d)
        for part in self.parts:
            if part.state in ("handling", "outgoing") and (self.contacts(part) & self.rear_geoms):
                part.last_rear_contact = d.time
            if part.state == "pass_through" and d.xpos[part.body, 0] >= 0.59:
                self.passed += 1
                self.relocate(part, [-1.7 + 0.10 * part.slot, 2.0, PARK_Z], False)
                part.state = "spare"
            if part.state != "outgoing":
                continue
            x, y, z = d.xpos[part.body]
            if x <= -0.57:
                # Use a 50 ms contact window so single-tick micro-bounces of the 27.8 g hollow endcap across roller gaps do not false-trigger.
                if abs(y - 0.50) > 0.11 or not (0.155 <= z <= 0.175) or (d.time - part.last_rear_contact) > 0.05:
                    raise RuntimeError(f"Part {part.serial} left the rear rollers unexpectedly.")
                self.sorted += 1
                print(f"OUT {part.serial} | rear travel {x - part.release_x:+.3f} m | t={d.time:.2f}", flush=True)
                self.relocate(part, [-1.7 + 0.10 * part.slot, 2.0, PARK_Z], False)
                part.state = "spare"

    def move(self, phase, seconds, pose, opening):
        """Interpolate arm joints and gripper opening with a quintic blend."""
        self.phase = phase
        start = self.d.ctrl[self.arm].copy()
        grip = self.d.ctrl[self.gripper]
        ticks = round(seconds / self.dt)
        for tick in range(1, ticks + 1):
            u = tick / ticks
            u = u**3 * (10 - 15 * u + 6 * u * u)
            self.d.ctrl[self.arm] = start + u * (pose - start)
            self.d.ctrl[self.gripper] = grip + u * (opening - grip)
            self.step()
            yield

    def require(self, condition, part, explanation):
        """Raise a contextual RuntimeError when a physical invariant fails."""
        if not condition:
            xyz = np.round(self.d.xpos[part.body], 4)
            raise RuntimeError(f"Part {part.serial}, {self.phase}, t={self.d.time:.2f}, xyz={xyz}: {explanation}")

    def run(self):
        """Main sorting state machine generator yielding once per simulation step."""
        d = self.d
        while self.limit is None or self.sorted < self.limit:
            self.phase = "waiting"
            self.step()
            yield
            if self.limit and d.time > PERIOD * (self.limit + 1) + 14:
                raise RuntimeError(f"Check timed out: fed={self.fed} sorted={self.sorted}")
            distance = float(d.sensor("station_eye").data[0])
            if not 0.06 < distance < 0.17:
                continue
            waiting = [p for p in self.parts if p.state == "incoming"]
            if not waiting:
                continue
            part = min(waiting, key=lambda p: p.serial)
            d.ctrl[self.feed] = 0
            yield from self.move("inspect", 0.42, self.high, OPEN)
            self.latest_frame = self.camera.capture(d)
            count, pose = self.latest_frame.detect_endcap_at(np.array([0, -0.50, 0.165]))
            if pose is None or count < 500:
                part.state = "pass_through"
                d.ctrl[self.feed] = ROLLER_SPEED
                print(f"PASS THROUGH {part.serial} | endcap {count} px", flush=True)
                continue
            est_x, est_y, est_yaw = pose
            self.require(abs(est_x) <= 0.035 and abs(est_y + 0.50) <= 0.035,
                         part, f"estimated pose out of station bounds: ({est_x:+.4f}, {est_y:+.4f})")
            x_pick = d.xpos[part.body, 0]
            self.require(x_pick - FEED_X > 0.43 and bool(self.contacts(part) & self.feed_geoms),
                         part, "part was not indexed on front rollers")
            pick_r = math.hypot(est_x, est_y)
            pick_yaw = math.atan2(est_y, est_x)
            # joint1 rotates CCW (+Z) while joint7 points downward (-Z, CW), so subtracting est_yaw aligns the pads flush with the 42 mm flange faces.
            pick_q7 = math.pi / 4 + (pick_yaw + math.pi / 2) - est_yaw
            pick_low = arm_pose(self.m, pick_r, LOW_Z)
            pick_low[0] = pick_yaw
            pick_low[6] = pick_q7
            pick_high = arm_pose(self.m, pick_r, HIGH_Z)
            pick_high[0] = pick_yaw
            pick_high[6] = pick_q7
            hold_pose = self.high.copy()
            hold_pose[6] = pick_q7
            part.state = "handling"
            yield from self.move("approach", 1.20, pick_low, OPEN)
            yield from self.move("grasp", 0.95, pick_low, 0)
            yield from self.move("lift", 1.22, pick_high, 0)
            yield from self.move("hold", 0.42, hold_pose, 0)
            yaw = d.qpos[self.joints[0]]
            d.ctrl[self.feed] = ROLLER_SPEED
            min_clearance = 1.0
            lost_ticks = 0
            for _ in self.move("turn", 3.35, self.rear_high, 0):
                contact_bodies = {self.m.geom_bodyid[g] for g in self.contacts(part)}
                lost_ticks = 0 if self.fingers <= contact_bodies else lost_ticks + 1
                # Tolerate <= 2 ticks (4 ms) of convex-hull seam contact flicker during rotation, then re-verify after align_rear.
                self.require(lost_ticks <= 2, part, "lost two-finger grasp")
                min_clearance = min(min_clearance, d.xpos[part.body, 2] - ROLLER_TOP_Z)
                yield
            yield from self.move("align_rear", 0.60, self.rear_high, 0)
            contact_bodies = {self.m.geom_bodyid[g] for g in self.contacts(part)}
            turn = math.degrees(d.qpos[self.joints[0]] - yaw)
            self.require(self.fingers <= contact_bodies and abs(turn - 180) < 0.5 and min_clearance > 0.14,
                         part, "carry verification failed")
            yield from self.move("lower", 1.25, self.rear_low, 0)
            yield from self.move("place", 0.30, self.rear_low, 0)
            part.release_x = d.xpos[part.body, 0]
            yield from self.move("release", 0.62, self.rear_low, OPEN)
            yield from self.move("retract", 0.98, self.rear_high, OPEN)
            contacts = self.contacts(part)
            on_rear = (d.time - part.last_rear_contact) <= 0.05 and (0.155 <= d.xpos[part.body, 2] <= 0.175)
            self.require(on_rear and not any(self.m.geom_bodyid[g] in self.fingers for g in contacts)
                         and d.xpos[part.body, 0] < part.release_x - 0.06, part, "rear line failed to take part")
            part.state = "outgoing"
            print(f"SORT {part.serial} | feed travel {x_pick - FEED_X:+.3f} m | endcap {count} px | "
                  f"yaw {math.degrees(est_yaw):+.1f} deg | base {turn:.2f} deg | clearance {min_clearance:.3f} m", flush=True)
            yield from self.move("return_home", 2.95, self.high, OPEN)
            yield from self.move("ready", 0.45, self.high, OPEN)


def main():
    """CLI entrypoint for headless --check verification or interactive 3D viewer."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", type=int, nargs="?", const=3, metavar="N", help="verify N complete parts, default 3")
    parser.add_argument("--port", type=int, default=8765, help="local camera HTTP port")
    args = parser.parse_args()
    if args.check is not None and args.check < 1:
        parser.error("--check requires a positive part count")
    if not 0 <= args.port <= 65535:
        parser.error("--port must be between 0 and 65535")
    model = mujoco.MjModel.from_xml_path(str(ROOT / "sorting_cell.xml"))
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
                window.cam.lookat[:] = [0, 0, 0.12]
            print(f"Wrist RGB-D: {url}", flush=True)
            start = time.perf_counter()
            for tick, _ in enumerate(cell.run()):
                if tick % 50 == 0:
                    cell.latest_frame = camera.capture(data)
                if tick % 8 == 0:
                    if not window.is_running():
                        return
                    window.sync()
                    time.sleep(max(0, start + data.time - time.perf_counter()))
    finally:
        camera.close()


if __name__ == "__main__":
    main()
