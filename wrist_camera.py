"""Wrist RGB-D camera and a read-only localhost interface."""
from contextlib import contextmanager
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
import struct
import threading
import zlib

import mujoco
import numpy as np

WIDTH, HEIGHT = 640, 480
CAMERA = "panda_wrist_rgb"


@dataclass(frozen=True)
class CameraFrame:
    """Single synchronized RGB-D camera capture with intrinsics and optical pose."""

    timestamp: float
    rgb: np.ndarray
    depth_m: np.ndarray
    K: np.ndarray
    T_world_optical: np.ndarray

    def orange_pixels_at(self, world_position):
        """Count orange pixels near a world point (retained for legacy cube demos)."""
        transform = self.T_world_optical
        xyz = transform[:3, :3].T @ (world_position - transform[:3, 3])
        if xyz[2] <= 0:
            return 0
        u, v = (self.K @ xyz)[:2] / xyz[2]
        x, y = round(u), round(v)
        radius = 36
        if x < 0 or x >= WIDTH or y < 0 or y >= HEIGHT:
            return 0
        roi = self.rgb[max(0, y - radius):min(HEIGHT, y + radius + 1),
                       max(0, x - radius):min(WIDTH, x + radius + 1)].astype(np.int16)
        r, g, b = roi.transpose(2, 0, 1)
        return int(np.count_nonzero((r > 115) & (r > g * 1.45) & (g > b + 12)))

    def detect_endcap_at(self, world_position, radius=64):
        """Detect an aluminum NEMA 17 endcap via RGB-D and return (count, (cx, cy, yaw))."""
        transform = self.T_world_optical
        xyz = transform[:3, :3].T @ (world_position - transform[:3, 3])
        if xyz[2] <= 0:
            return 0, None
        u, v = (self.K @ xyz)[:2] / xyz[2]
        cx, cy = round(u), round(v)
        if cx < 0 or cx >= WIDTH or cy < 0 or cy >= HEIGHT:
            return 0, None
        y0, y1 = max(0, cy - radius), min(HEIGHT, cy + radius + 1)
        x0, x1 = max(0, cx - radius), min(WIDTH, cx + radius + 1)
        rgb = self.rgb[y0:y1, x0:x1].astype(np.int16)
        dep = self.depth_m[y0:y1, x0:x1]
        ys, xs = np.mgrid[y0:y1, x0:x1]
        pts_cam = np.stack([
            (xs - self.K[0, 2]) * dep / self.K[0, 0],
            (ys - self.K[1, 2]) * dep / self.K[1, 1],
            dep,
        ], axis=-1)
        pts_w = pts_cam @ transform[:3, :3].T + transform[:3, 3]
        # Segment bright, low-saturation aluminum pixels elevated above the 0.160 m rollers.
        lum = rgb.mean(axis=-1)
        sat = rgb.max(axis=-1) - rgb.min(axis=-1)
        mask = (pts_w[..., 2] > 0.163) & (pts_w[..., 2] < 0.180) & (lum > 110) & (sat < 45)
        count = int(np.count_nonzero(mask))
        if count < 500:
            return count, None
        xy = pts_w[mask, :2]
        center = xy.mean(axis=0)
        rel = xy - center
        outer = rel[np.sum(rel * rel, axis=1) > 0.015 ** 2]
        if len(outer) < 20:
            outer = rel
        # Minimize axis-aligned bounding-box area across 90 deg to recover square flange yaw.
        angles = np.linspace(-math.pi / 4, math.pi / 4, 91)
        ca, sa = np.cos(angles), np.sin(angles)
        rx = outer[:, 0:1] * ca + outer[:, 1:2] * sa
        ry = -outer[:, 0:1] * sa + outer[:, 1:2] * ca
        areas = (rx.max(axis=0) - rx.min(axis=0)) * (ry.max(axis=0) - ry.min(axis=0))
        est_yaw = float(angles[int(np.argmin(areas))])
        return count, (float(center[0]), float(center[1]), est_yaw)


class WristCamera:
    """Offscreen MuJoCo RGB-D renderer bound to the wrist RGB camera."""

    def __init__(self, model, name=CAMERA):
        self.renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)
        self.options = mujoco.MjvOption()
        self.options.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 0
        self.index = model.camera(name).id
        focal = HEIGHT / (2 * math.tan(math.radians(model.cam_fovy[self.index]) / 2))
        self.K = np.array([[focal, 0, (WIDTH - 1) / 2], [0, focal, (HEIGHT - 1) / 2], [0, 0, 1]])

    def capture(self, data):
        """Render RGB + metric depth and return CameraFrame in optical convention (+X right, +Y down, +Z forward)."""
        self.renderer.update_scene(data, camera=self.index, scene_option=self.options)
        rgb = self.renderer.render()
        self.renderer.enable_depth_rendering()
        try:
            depth = self.renderer.render()
        finally:
            self.renderer.disable_depth_rendering()
        pose = np.eye(4)
        pose[:3, 3] = data.cam_xpos[self.index]
        pose[:3, :3] = data.cam_xmat[self.index].reshape(3, 3) @ np.diag([1, -1, -1])
        return CameraFrame(float(data.time), rgb, depth, self.K, pose)

    def close(self):
        """Release the offscreen MuJoCo renderer."""
        self.renderer.close()


def rgb_png(rgb):
    """Encode an HxWx3 uint8 RGB array as PNG bytes without external dependencies."""
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    h, w = rgb.shape[:2]
    scanlines = np.zeros((h, 1 + w * 3), dtype=np.uint8)
    scanlines[:, 1:] = rgb.reshape(h, -1)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(scanlines.tobytes(), 2)) + chunk(b"IEND", b""))


@contextmanager
def camera_server(cell, port):
    """Serve live RGB preview, /rgb.png, /frame.npz, and /status.json over localhost HTTP."""
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            if (not getattr(cell,"manual",False) or self.headers.get("X-Review") != "1"
                    or self.headers.get("Host") != f"127.0.0.1:{self.server.server_port}"
                    or self.headers.get("Origin") != f"http://127.0.0.1:{self.server.server_port}"):
                return self.send_error(403)
            if not cell.submit(self.path):
                return self.send_error(409)
            self.send_response(204)
            self.end_headers()

        def do_GET(self):
            path = self.path.partition("?")[0]
            sample = cell.latest_frame
            extra = cell.web(path) if hasattr(cell,"web") else None
            if extra:
                mime,body = extra
            elif path == "/":
                mime = "text/html; charset=utf-8"
                body = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<title>Panda 腕部相机</title><style>body{margin:2em auto;max-width:680px;background:#182024;color:#e8eff1;font:18px system-ui}
img{width:100%;height:auto}a{color:#9edcdb}</style><h2>Panda 腕部相机</h2>
<img alt="腕部实时 RGB 图像" id="cam"><p><a href="/frame.npz">下载当前 RGB-D 帧</a></p>
<script>const cam=document.getElementById('cam');function refresh(){cam.src='/rgb.png?t='+Date.now()}
cam.onload=()=>setTimeout(refresh,100);cam.onerror=()=>setTimeout(refresh,400);refresh()</script></html>""".encode()
            elif sample is None:
                self.send_error(503, "Waiting for first camera frame")
                return
            elif path == "/rgb.png":
                mime, body = "image/png", rgb_png(sample.rgb)
            elif path == "/frame.npz":
                buf = io.BytesIO()
                np.savez_compressed(buf, rgb=sample.rgb, depth_m=sample.depth_m, K=sample.K,
                                    T_world_optical=sample.T_world_optical, sim_time=sample.timestamp)
                mime, body = "application/octet-stream", buf.getvalue()
            elif path == "/status.json":
                mime = "application/json"
                body = json.dumps(dict(camera=CAMERA, sim_time=sample.timestamp, width=WIDTH,
                                       height=HEIGHT, phase=cell.phase, fed=cell.fed, sorted=cell.sorted)).encode()
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
                pass

        def log_message(self, *args):
            pass

    try:
        server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    except OSError as exc:
        if exc.errno not in (48, 98, 10048) and getattr(exc, "winerror", None) != 10048:
            raise
        server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    try:
        yield f"http://127.0.0.1:{server.server_port}/"
    finally:
        server.shutdown()
        server.server_close()
        worker.join()
