"""Run the Panda table-to-conveyor demo with MuJoCo."""

import argparse
import math
import os
import time
from pathlib import Path

import mujoco
import numpy as np

from panda_kinematics import arm_pose


ROOT = Path(__file__).resolve().parent
SCENE = ROOT / "workcell.xml"
OPEN = 255.0
TABLE_HEIGHT = 0.160
CUBE_HALF = 0.025
FPS = 25


def trajectory(model):
    # The two stations are opposite each other. Joint 1 sweeps from -90 to +90 degrees.
    def station_pose(height, yaw):
        q = arm_pose(model, 0.50, height)
        q[0] = math.radians(yaw)
        return q

    front = station_pose(0.38, -90)
    grasp = station_pose(0.189, -90)
    rear = station_pose(0.38, 90)
    place = station_pose(0.190, 90)
    # Each target specifies a phase name, seconds, arm pose, gripper and roller speed.
    return [
        ("ready", 0.50, front, OPEN, 0),
        ("approach", 1.30, grasp, OPEN, 0),
        ("align", 0.45, grasp, OPEN, 0),
        ("grasp", 0.80, grasp, 0, 0),
        ("lift", 1.35, front, 0, 0),
        ("hold", 0.50, front, 0, 0),
        ("turn", 3.75, rear, 0, 0),
        ("align_rear", 0.65, rear, 0, 0),
        ("lower", 1.35, place, 0, 0),
        ("settle", 0.45, place, 0, 0),
        ("release", 0.65, place, OPEN, 0),
        ("retreat", 1.00, rear, OPEN, 0),
        ("convey", 0.45, rear, OPEN, 8),
        ("transport", 2.15, rear, OPEN, 8),
        ("brake", 0.45, rear, OPEN, 0),
        ("done", 0.65, rear, OPEN, 0),
    ]


class Transfer:
    def __init__(self, model, data):
        self.model, self.data = model, data
        self.arm = np.array([model.actuator(f"panda_actuator{i}").id for i in range(1, 8)])
        self.qpos = np.array([model.joint(f"panda_joint{i}").qposadr[0] for i in range(1, 8)])
        self.gripper = model.actuator("panda_actuator8").id
        self.motors = [i for i in range(model.nu) if model.actuator(i).name.startswith("conveyor_motor")]
        self.drums = {i for i in range(model.ngeom) if model.geom(i).name.startswith("drum")}
        self.fingers = {model.body("panda_left_finger").id, model.body("panda_right_finger").id}
        self.cube = model.geom("parcel").id
        self.table = model.geom("tabletop").id
        self.plan = trajectory(model)

    def contacts(self):
        others = set()
        for c in self.data.contact:
            if c.geom1 == self.cube:
                others.add(c.geom2)
            elif c.geom2 == self.cube:
                others.add(c.geom1)
        bodies = {self.model.geom_bodyid[g] for g in others}
        return self.fingers.issubset(bodies), bool(self.fingers & bodies), others

    def steps(self):
        model, data = self.model, self.data
        mujoco.mj_resetData(model, data)
        _, _, prev_arm, prev_grip, prev_speed = self.plan[0]
        data.qpos[self.qpos] = prev_arm
        for i in (1, 2):
            data.joint(f"panda_finger_joint{i}").qpos[:] = 0.04
        data.ctrl[self.arm] = prev_arm
        data.ctrl[self.gripper] = prev_grip
        mujoco.mj_forward(model, data)
        self.samples = {}
        self.turn_grip = True
        self.clearance = math.inf
        dt = model.opt.timestep
        for phase, duration, arm, grip, speed in self.plan:
            count = round(duration / dt)
            for i in range(1, count + 1):
                t = i / count
                blend = t**3 * (10 - 15*t + 6*t*t)
                data.ctrl[self.arm] = prev_arm + blend * (arm - prev_arm)
                data.ctrl[self.gripper] = prev_grip + blend * (grip - prev_grip)
                data.ctrl[self.motors] = prev_speed + blend * (speed - prev_speed)
                mujoco.mj_step(model, data)
                if phase == "turn":
                    both, _, _ = self.contacts()
                    self.turn_grip &= both
                    self.clearance = min(self.clearance, data.body("cube").xpos[2] - CUBE_HALF - TABLE_HEIGHT)
                yield phase
            both, either, geoms = self.contacts()
            self.samples[phase] = (data.body("cube").xpos.copy(), data.qpos[self.qpos[0]], both, either, geoms)
            prev_arm, prev_grip, prev_speed = arm, grip, speed

    def verify(self):
        s = self.samples
        rotation = math.degrees(s["align_rear"][1] - s["hold"][1])
        shift = s["done"][0][1] - s["retreat"][0][1]
        final_pos = s["done"][0]
        checks = {
            "starts on the tabletop": self.table in s["ready"][4],
            "both fingers grasp the cube": s["grasp"][2],
            "held clear throughout the turn": self.turn_grip and self.clearance > 0.12,
            "base turns 180 degrees": abs(rotation - 180) < 0.5,
            "released on rear rollers": (not s["retreat"][3] and bool(self.drums & s["retreat"][4])
                                        and np.linalg.norm(s["retreat"][0][:2] - [0, 0.5]) < 0.04),
            "cube carried along conveyor": (shift > 0.15 and bool(self.drums & s["done"][4])
                                             and abs(final_pos[0]) < 0.12 and final_pos[1] < 0.95),
        }
        print(f"MuJoCo {mujoco.__version__} | {self.data.time:.2f} s | base turn {rotation:.2f} deg"
              f" | minimum carry clearance {self.clearance:.3f} m | roller travel {shift:.3f} m")
        for name, passed in checks.items():
            print(f"  [{'PASS' if passed else 'FAIL'}] {name}")
        if not all(checks.values()):
            raise RuntimeError("Transfer verification failed.")


def set_camera(camera):
    camera.azimuth = 170
    camera.elevation = -21
    camera.distance = 1.88
    camera.lookat[:] = [0, 0.12, 0.14]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--check", action="store_true", help="run once headless and check physical contacts")
    modes.add_argument("--video", type=Path, help="write one demonstration to an MP4 file")
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    demo = Transfer(model, data)
    if args.check:
        for _ in demo.steps():
            pass
        demo.verify()
        return
    if args.video:
        render_video(demo, args.video)
        return

    from mujoco import viewer
    with viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as window:
        with window.lock():
            set_camera(window.cam)
        while window.is_running():
            start = time.perf_counter()
            for step, _ in enumerate(demo.steps()):
                if step % 8 == 0:
                    if not window.is_running():
                        return
                    window.sync()
                    time.sleep(max(0.0, start + data.time - time.perf_counter()))
            demo.verify()


def render_video(demo, path):
    import imageio_ffmpeg
    from PIL import Image, ImageDraw, ImageFont

    path.parent.mkdir(parents=True, exist_ok=True)
    width, height = 1280, 720
    camera = mujoco.MjvCamera()
    set_camera(camera)
    font_path = Path(os.getenv("WINDIR", "C:/Windows")) / "Fonts" / "msyh.ttc"
    chinese = font_path.is_file()
    font = ImageFont.truetype(str(font_path), 26) if chinese else ImageFont.load_default(size=26)
    labels = {
        "ready": "前方取件", "approach": "下降对准方块", "align": "下降对准方块",
        "grasp": "夹紧方块", "lift": "从桌面抬起", "hold": "从桌面抬起",
        "turn": "转向后方传送台", "align_rear": "到达后方传送台",
        "lower": "下降放置", "settle": "下降放置", "release": "张开夹爪",
        "retreat": "夹爪抬离", "convey": "滚筒输送", "transport": "滚筒输送",
        "brake": "滚筒减速", "done": "输送完成",
    }
    with mujoco.Renderer(demo.model, height=height, width=width) as renderer:
        writer = imageio_ffmpeg.write_frames(str(path), (width, height), fps=FPS, codec="libx264",
                                             output_params=["-crf", "19", "-movflags", "+faststart"])
        writer.send(None)
        try:
            stride = round(1 / (FPS * demo.model.opt.timestep))
            for i, phase in enumerate(demo.steps()):
                if i % stride == 0:
                    renderer.update_scene(demo.data, camera=camera)
                    frame = Image.fromarray(renderer.render())
                    draw = ImageDraw.Draw(frame, "RGBA")
                    label = labels[phase] if chinese else phase.replace("_", " ").title()
                    if phase in ("turn", "align_rear"):
                        angle = 90 + math.degrees(demo.data.qpos[demo.qpos[0]])
                        label += f"   {angle:.0f}°"
                    draw.rounded_rectangle((28, 28, 68 + draw.textlength(label, font), 82),
                                           radius=9, fill=(15, 39, 47, 220))
                    draw.text((48, 54), label, font=font, anchor="lm", fill="white")
                    writer.send(frame.tobytes())
            demo.verify()
        finally:
            writer.close()


if __name__ == "__main__":
    main()
