"""Cable-gland workcell. Indexed belt, physical grasps and eight circulating pallets."""

import argparse
import json
import math
import time
from collections import deque
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

import mujoco as mj
import numpy as np

from panda_kinematics import arm_pose
from sensor_noise import PROFILES, perturb
from wrist_camera import WristCamera, camera_server, rgb_png
from wrist_inspection import inspect_wrist

ROOT = Path(__file__).resolve().parent
TYPES = ("uncertain", "good", "defect")
OPEN = 255.0
Z_HIGH = 0.388
Z_GRIP = 0.1475
R = 0.14
PITCH = (2 + 2 * math.pi * R) / 8
LOAD = (PITCH / 2, 0.41)
UNLOAD = (-PITCH / 2, 0.41)
PICK = (0.0, -0.49)
BINS = {"pass": (0.49, -0.046), "reject": (-0.466, -0.16)}


def smooth(t):
    return t**3 * (10 - 15 * t + 6 * t * t)


def track(s):
    """Arc length from the middle of the near straight, CCW."""
    s = (s + 0.5) % (8 * PITCH)
    if s < 1:
        return s - 0.5, 0.41, 0.0
    s -= 1
    if s < math.pi * R:
        a = s / R
        return 0.5 + R * math.sin(a), 0.55 - R * math.cos(a), a
    s -= math.pi * R
    if s < 1:
        return 0.5 - s, 0.69, math.pi
    a = math.pi + (s - 1) / R
    return -0.5 + R * math.sin(a), 0.55 - R * math.cos(a), a


def estimate(frame, xy):
    """Fit a minimum area rectangle to the elevated depth points of one gland."""
    v, u = np.indices(frame.depth_m.shape)
    z = frame.depth_m
    points = np.stack(
        [(u - frame.K[0, 2]) * z / frame.K[0, 0], (v - frame.K[1, 2]) * z / frame.K[1, 1], z],
        axis=-1,
    )
    xyz = points @ frame.T_world_optical[:3, :3].T + frame.T_world_optical[:3, 3]
    mask = (xyz[:, :, 2] > 0.138) & (xyz[:, :, 2] < 0.168)
    diff = xyz[mask, :2] - xy
    diff = diff[(diff**2).sum(axis=1) < 0.033**2]
    if len(diff) < 300:
        raise RuntimeError(f"No gland at {xy}, {len(diff)} depth samples")
    angles = np.linspace(-math.pi / 4, math.pi / 4, 181)
    c, s = np.cos(angles), np.sin(angles)
    x, y = diff.T
    dx = np.ptp(x[:, None] * c + y[:, None] * s, axis=0)
    dy = np.ptp(y[:, None] * c - x[:, None] * s, axis=0)
    i = np.argmin(dx * dy)
    yaw = angles[i] + (math.pi / 2 if dy[i] > dx[i] else 0.0)
    return yaw


@dataclass
class Job:
    serial: int
    kind: str
    body: int
    version: int = 1
    slot: int = -1
    image: bytes = b""
    ready_at: float = math.inf

    @property
    def key(self):
        return self.slot + 1, self.serial, self.version


class Cell:
    def __init__(
        self,
        seed=None,
        limit=None,
        manual=False,
        log=None,
        imaging="ideal",
        noise_seed=2026,
        raw_noise=False,
    ):
        self.m = m = mj.MjModel.from_xml_path(str(ROOT / "gland_cell.xml"))
        self.d = d = mj.MjData(m)
        # Stiffer position servo for the parallel jaws, retaining the motor force limits.
        m.actuator_gainprm[7, 0] *= 6
        m.actuator_biasprm[7, 1] *= 6
        m.actuator_biasprm[7, 2] *= 2.5
        self.dt = m.opt.timestep
        self.rng = np.random.default_rng(seed)
        self.imaging = imaging
        self.noise_seed = noise_seed
        self.denoise = imaging != "ideal" and not raw_noise
        self.limit, self.manual, self.log = limit, manual, log
        self.camera = WristCamera(m)
        self.inspector = WristCamera(m, "inspection_rgb")
        self.latest_frame = self.inspection_frame = None
        self.last_check = None
        self.routes = {"pass": 0, "review": 0, "reject": 0}
        self.history = deque(maxlen=6)
        self.phase = "start"
        self.lamp("ok")
        self.fed = self.sorted = self.reviewed = 0
        self.queue = deque()
        self.free = deque(range(16))
        self.finished = deque()
        self.slots = {}
        self.requests = deque()
        self.tickets = {}
        self.answers = {}
        self.offset = 0
        self.spin = None
        self.belt = d.joint("drive")
        self.pallets = [d.joint(f"loop_path{i}") for i in range(8)]
        self.fingers = {m.body(f"panda_{side}_finger").id for side in ("left", "right")}
        self.home = self.pose(PICK, Z_HIGH)
        d.qpos[:7] = d.ctrl[:7] = self.home
        d.qpos[7:9] = 0.04
        d.ctrl[7] = OPEN
        for i in range(16):
            self.hide(i)
        # Seven-segment numbers follow the physical trays around the track.
        for slot, segments in enumerate(
            ("12", "01346", "01236", "1256", "02356", "023456", "012", "0123456")
        ):
            for k in range(7):
                m.geom(f"loop_digit{k}_{slot}").rgba[3] = float(str(k) in segments)
        self.index(0.0, 0.0)
        self.feed(-0.57)
        mj.mj_forward(m, d)

    def close(self):
        self.camera.close()
        self.inspector.close()

    def event(self, job, event, **fields):
        info = dict(
            t=round(self.d.time, 3),
            serial=job.serial,
            kind=job.kind,
            event=event,
            slot=job.slot + 1,
            version=job.version,
            **fields,
        )
        print(json.dumps(info), flush=True)
        if self.log:
            self.log.write(json.dumps(info) + "\n")
            self.log.flush()

    def pose(self, xy, z, yaw=None):
        theta = math.atan2(xy[1], xy[0])
        q = arm_pose(self.m, math.hypot(*xy), z)
        q[0] = theta
        if yaw is not None:
            q[6] += math.remainder(theta - yaw, math.pi)
        if np.any(q < self.m.actuator_ctrlrange[:7, 0]) or np.any(
            q > self.m.actuator_ctrlrange[:7, 1]
        ):
            raise ValueError(f"Unreachable pose {xy} at {z}")
        return q

    def hide(self, i):
        d, m = self.d, self.m
        joint = d.joint(f"free{i:02}")
        joint.qpos[:] = [-0.6 + i * 0.07, 1.4, -0.62, 1, 0, 0, 0]
        joint.qvel[:] = 0
        for name in TYPES:
            geom = m.geom(f"{name}{i:02}")
            geom.matid[0] = -1
            geom.rgba[3] = 0

    def feed(self, x):
        if self.limit and self.fed >= self.limit:
            return
        if len(self.finished) >= 3 or not self.free:
            i = self.finished.popleft()
            self.hide(i)
            self.free.append(i)
        self.fed += 1
        i = self.free.popleft()
        kind = TYPES[(self.fed - 1) % 3]
        yaw = self.rng.uniform(-math.pi, math.pi)
        geom = self.m.geom(f"{kind}{i:02}")
        geom.matid[0] = self.m.material("nylon").id
        geom.rgba[:] = self.m.material("nylon").rgba
        joint = self.d.joint(f"free{i:02}")
        joint.qpos[:] = [x, -0.49, 0.1302, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        joint.qvel[:] = 0
        job = Job(self.fed, kind, self.m.body(f"part{i:02}").id)
        self.queue.append(job)
        self.event(job, "feed", yaw=round(math.degrees(yaw), 2))

    def index(self, offset, speed):
        # Servo-driven free bodies give the contacts physical surface velocities,
        # including the angular velocity on bends. Never prescribe the part pose.
        for i, joint in enumerate(self.pallets):
            x, y, a = track((i - 0.5) * PITCH + offset)
            joint.qpos[:] = [x, y, 0, math.cos(a / 2), 0, 0, math.sin(a / 2)]
            joint.qvel[:] = [
                speed * math.cos(a),
                speed * math.sin(a),
                0,
                0,
                0,
                speed / R if abs(x) > 0.5 else 0.0,
            ]

    def rotate(self, n):
        if self.spin is not None:
            raise RuntimeError("Carrier drive busy")
        if n:
            self.spin = (self.d.time, n, 1.0 + 1.28 * n)

    def step(self, speed=0.0):
        d = self.d
        self.belt.qpos[0] = 0
        self.belt.qvel[0] = speed
        distance, velocity = self.offset * PITCH, 0.0
        if self.spin:
            start, n, duration = self.spin
            t = min(1.0, (d.time - start) / duration)
            distance += smooth(t) * n * PITCH
            velocity = 30 * t * t * (1 - t) ** 2 * n * PITCH / duration
            if t >= 1.0:
                self.offset = (self.offset + n) % 8
                self.spin = None
        self.index(distance, velocity)
        d.qfrc_applied[:7] = d.qfrc_bias[:7]
        mj.mj_step(self.m, d)
        while self.requests:
            key, result = self.requests.popleft()
            pending = self.slots.get(key[0] - 1)
            if pending and pending.key == key and key not in self.answers:
                self.answers[key] = result
                self.event(pending, "manual_review", result=result)
        for i, job in self.slots.items():
            if not self.manual and d.time >= job.ready_at and job.key not in self.answers:
                self.answers[job.key] = "reject"  # Unattended demo quarantines unconfirmed parts.
                self.event(job, "demo_review", result=self.answers[job.key])
            if job.key in self.answers:
                self.m.geom(f"loop_status{i}").rgba[:3] = (0.08, 0.86, 0.62)

    def lamp(self, state):
        for name, color in [
            ("ok", (0.06, 0.93, 0.42)),
            ("wait", (1, 0.51, 0.02)),
            ("error", (1, 0.06, 0.03)),
        ]:
            lamp = self.m.geom(f"lamp_{name}")
            lamp.matid[0] = -1
            lamp.rgba[:3] = np.array(color) * (1.0 if name == state else 0.2)

    def wait(self, seconds):
        for _ in range(round(seconds / self.dt)):
            self.step()
            yield

    def move(self, name, seconds, target, grip):
        self.phase = name
        start = self.d.ctrl[:8].copy()
        delta = np.r_[target, grip] - start
        ticks = round(seconds / self.dt)
        for i in range(ticks):
            self.d.ctrl[:8] = start + smooth((i + 1) / ticks) * delta
            self.step()
            yield

    def contacts(self, job):
        others = set()
        for c in self.d.contact:
            a, b = self.m.geom_bodyid[c.geom]
            if a == job.body:
                others.add(b)
            if b == job.body:
                others.add(a)
        return others

    def require(self, test, job, msg):
        if not test:
            self.phase = "ALARM: " + msg
            self.lamp("error")
            self.event(job, "alarm", reason=msg, xyz=self.d.xpos[job.body].round(5).tolist())
            raise RuntimeError(f"{job.serial}: {msg} at {self.d.time:.3f}")

    def capture_wrist(self):
        # Preview refreshes must not consume the simulation or inspection RNG.
        seed = self.noise_seed + round(self.d.time / self.dt)
        return perturb(self.camera.capture(self.d), self.imaging, seed)

    def inspect_pick(self, job):
        """Latch the exact RGB-D exposure used for this indexed pick."""
        self.phase = "wrist inspection"
        frame = self.capture_wrist()
        self.latest_frame = frame
        yaw = estimate(frame, PICK)
        result = inspect_wrist(frame, PICK, yaw, denoise=self.denoise)
        self.routes[result.route] += 1
        job.image = rgb_png(frame.rgb)
        job.version += 1
        measurement = {
            **asdict(result),
            "imaging": self.imaging,
            "denoise": self.denoise,
            "noise_seed": self.noise_seed + round(frame.timestamp / self.dt),
        }
        record = dict(serial=job.serial, version=job.version, t=frame.timestamp, **measurement)
        self.last_check = (record, job.image)
        self.event(job, "wrist", **measurement)
        return result.route, yaw

    def transfer(self, job, src, dst, tray=False, yaw=None):
        d = self.d
        if yaw is None:
            self.latest_frame = self.capture_wrist()
            yaw = estimate(self.latest_frame, src)
        pos = d.xpos[job.body].copy()
        self.require(
            np.linalg.norm(pos[:2] - src) < 0.006 and abs(pos[2] - 0.13) < 0.004, job, "off station"
        )
        self.event(job, "grasp", angle=round(math.degrees(yaw), 1))
        low, high = (self.pose(src, z, yaw) for z in (Z_GRIP, Z_HIGH))
        yield from self.move("approach", 1.24, low, OPEN)
        yield from self.move("close", 0.82, low, 0)
        yield from self.move("lift", 1.26, high, 0)
        self.require(self.fingers <= self.contacts(job), job, "grip")
        target = self.pose(dst, Z_HIGH, 0.0 if tray else None)
        seconds = 1.35 + 0.68 * abs(high[0] - target[0])
        for _ in self.move("transfer", seconds, target, 0):
            self.require(d.xpos[job.body, 2] > 0.30, job, "dropped in transit")
            yield
        self.require(self.fingers <= self.contacts(job), job, "lost grip")
        if tray:
            # Closed-loop placement using simulated in-hand displacement.
            yield from self.wait(0.35)
            tip = d.body("panda_hand")
            center = tip.xpos + 0.1029 * tip.xmat.reshape(3, 3)[:, 2]
            shift = d.xpos[job.body, :2] - center[:2]
            drop = self.pose(dst - shift, Z_GRIP + 0.004, 0.0)
        else:
            drop = self.pose(dst, 0.251)
        yield from self.move("lower", 1.25, drop, 0)
        yield from self.move("release", 0.64, drop, OPEN)
        yield from self.move("retract", 1.1, target, OPEN)
        p = d.xpos[job.body]
        if tray:
            self.require(
                np.linalg.norm(p[:2] - dst) < 0.006 and abs(p[2] - 0.13) < 0.003,
                job,
                "tray placement",
            )
        else:
            self.require(
                np.max(np.abs(p[:2] - dst)) < 0.11 and 0.012 < p[2] < 0.18, job, "missed bin"
            )

    def finish(self, job, result):
        self.finished.append(job.body - self.m.body("part00").id)
        self.sorted += 1
        self.history.appendleft((job.serial, result))
        self.event(job, "bin", result=result)

    def home_arm(self):
        seconds = 1.1 + 0.67 * abs(self.d.ctrl[0] - self.home[0])
        yield from self.move("home", seconds, self.home, OPEN)

    def inspect(self):
        job = self.queue[-1]
        if not job.image:
            self.inspection_frame = self.inspector.capture(self.d)
            job.image = rgb_png(self.inspection_frame.rgb)
            self.event(job, "photo")

    def advance(self):
        if self.queue:
            self.phase = "index belt"
            ticks = round(1.85 / self.dt)
            for i in range(ticks):
                t = (i + 0.5) / ticks
                self.step(0.19 * 30 * t * t * (1 - t) ** 2 / (ticks * self.dt))
                yield
        self.feed(-0.57)
        yield from self.wait(0.28)
        if self.queue:
            self.inspect()

    def review(self, job):
        i = job.slot
        self.rotate((-self.offset - i) % 8)
        while self.spin:
            self.phase = "index review"
            self.step()
            yield
        yield from self.move("review pickup", 3.7, self.pose(UNLOAD, Z_HIGH), OPEN)
        result = self.answers.get(job.key)
        self.require(
            self.tickets[i] == job.key
            and result in BINS
            and self.m.body(f"loop_tray{i}").id in self.contacts(job),
            job,
            "identity mismatch",
        )
        self.event(job, "verified", result=result)
        yield from self.transfer(job, UNLOAD, BINS[result])
        self.finish(job, result)
        self.reviewed += 1
        del self.answers[job.key], self.slots[i], self.tickets[i]
        self.m.geom(f"loop_status{i}").rgba[:3] = (0.53, 0.62, 0.7)
        yield from self.home_arm()

    def web(self, path):
        if path == "/":
            return "text/html; charset=utf-8", (ROOT / "review.html").read_bytes()
        snapshot = self.last_check
        if snapshot and path == "/decision.json":
            import base64

            record, png = snapshot
            return "application/json", json.dumps(
                dict(**record, image=base64.b64encode(png).decode())
            ).encode()
        if path == "/inspection.png" and self.inspection_frame is not None:
            return "image/png", rgb_png(self.inspection_frame.rgb)
        jobs = list(self.slots.values())
        if path == "/review.json":
            return "application/json", json.dumps(
                {
                    "manual": self.manual,
                    "imaging": self.imaging,
                    "denoise": self.denoise,
                    "decision": self.last_check[0] if self.last_check else None,
                    "phase": self.phase,
                    "fed": self.fed,
                    "sorted": self.sorted,
                    "jobs": [[*j.key, self.answers.get(j.key)] for j in jobs],
                    "history": list(self.history),
                }
            ).encode()
        for job in jobs:
            if path == "/photo/{}/{}/{}".format(*job.key):
                return "image/png", job.image

    def submit(self, path):
        for job in list(self.slots.values()):
            for result in BINS:
                if (
                    path == "/review/{}/{}/{}/{}".format(*job.key, result)
                    and job.key not in self.answers
                ):
                    self.requests.append((job.key, result))
                    return True
        return False

    def run(self):
        yield from self.wait(0.32)
        self.inspect()
        for _ in range(3):
            yield from self.advance()
        while self.limit is None or self.sorted < self.limit:
            if self.phase != "waiting for review":
                self.lamp("wait" if self.slots else "ok")
            ready = next((j for j in self.slots.values() if j.key in self.answers), None)
            if ready:
                while self.spin:
                    self.step()
                    yield
                yield from self.review(ready)
                continue
            if not self.queue or len(self.slots) == 8:
                self.phase = "waiting for review"
                self.step()
                yield
                continue
            job = self.queue.popleft()
            route, yaw = self.inspect_pick(job)
            yield from self.wait(0.25)
            if route == "review":
                while self.spin:
                    self.step()
                    yield
                i = (1 - self.offset) % 8
                while i in self.slots:
                    self.rotate(1)
                    while self.spin:
                        self.step()
                        yield
                    i = (1 - self.offset) % 8
                yield from self.transfer(job, PICK, LOAD, True, yaw)
                job.slot = i
                job.ready_at = self.d.time + 6.0
                self.tickets[i] = job.key
                self.slots[i] = job
                self.m.geom(f"loop_status{i}").rgba[:3] = (1, 0.48, 0.02)
                self.event(job, "buffer")
                self.lamp("wait")
                self.rotate(7)
            else:
                yield from self.transfer(job, PICK, BINS[route], yaw=yaw)
                self.finish(job, route)
            yield from self.home_arm()
            yield from self.advance()


def preview(cell, name):
    from PIL import Image

    with mj.Renderer(cell.m, height=1200, width=1680) as renderer:
        for angle, elev, dist, view in [(112, -37, 2.75, "overview"), (90, -89.9, 2.54, "top")]:
            cam = mj.MjvCamera()
            mj.mjv_defaultCamera(cam)
            cam.azimuth, cam.elevation, cam.distance = angle, elev, dist
            cam.lookat[:] = [0, 0.085, 0.065]
            renderer.update_scene(cell.d, cam)
            Image.fromarray(renderer.render()).save(name / f"gland_{view}.png")


def interactive(cell, args):
    import webbrowser

    from mujoco import viewer

    with (
        camera_server(cell, args.port) as url,
        viewer.launch_passive(cell.m, cell.d, show_left_ui=False, show_right_ui=False) as window,
    ):
        with window.lock():
            window.cam.azimuth, window.cam.elevation = 112, -37
            window.cam.distance = 2.82
            window.cam.lookat[:] = [0, 0.085, 0.065]
        print(f"Review: {url}", flush=True)
        webbrowser.open(url)
        start = time.perf_counter()
        for tick, _ in enumerate(cell.run()):
            if tick % 80 == 0:
                cell.latest_frame = cell.capture_wrist()
            if tick % 10 == 0:
                if not window.is_running():
                    break
                window.sync()
                time.sleep(max(0, start + cell.d.time / args.speed - time.perf_counter()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--manual", action="store_true", help="open operator review page")
    modes.add_argument("--check", type=int, nargs="?", const=4, metavar="N")
    parser.add_argument("--seed", type=int)
    parser.add_argument(
        "--imaging",
        choices=PROFILES,
        default="ideal",
        help="Wrist RGB-D noise profile (simulated, uncalibrated)",
    )
    parser.add_argument("--noise-seed", type=int, default=2026)
    parser.add_argument(
        "--raw-noise", action="store_true", help="Use baseline detector on perturbed frames"
    )
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument(
        "--preview", action="store_true", help="save two real renders during --check"
    )
    args = parser.parse_args()
    if args.check is not None and args.check < 1 or args.speed <= 0 or not 0 <= args.port <= 65535:
        parser.error("Invalid check count, speed or port")
    if args.noise_seed < 0:
        parser.error("Noise seed must be nonnegative")
    if args.preview and not args.check:
        parser.error("--preview requires --check")
    out = ROOT / "outputs"
    (out / "logs").mkdir(parents=True, exist_ok=True)
    log = out / "logs" / datetime.now().strftime("gland_%Y%m%d_%H%M%S_%f.jsonl")
    print(f"Log: {log}", flush=True)
    with log.open("w", encoding="utf8") as stream:
        cell = Cell(
            args.seed,
            args.check,
            args.manual,
            stream,
            args.imaging,
            args.noise_seed,
            args.raw_noise,
        )
        try:
            if args.check:
                for tick, _ in enumerate(cell.run()):
                    if args.preview and tick == round(23.8 / cell.dt):
                        (out / "images").mkdir(exist_ok=True)
                        preview(cell, out / "images")
                    if cell.d.time > 65 * args.check + 25:
                        raise RuntimeError("Cell cycle timeout")
                if (
                    cell.fed != args.check
                    or cell.sorted != cell.fed
                    or cell.slots
                    or cell.reviewed != cell.routes["review"]
                    or sum(cell.routes.values()) != cell.fed
                    or cell.d.warning.number.any()
                ):
                    raise RuntimeError("Unbalanced flow or physics warning")
                print(
                    f"PASS | {cell.sorted}/{cell.fed} delivered | {cell.reviewed} reviewed | {cell.routes}"
                )
            else:
                interactive(cell, args)
        finally:
            cell.close()


if __name__ == "__main__":
    main()
