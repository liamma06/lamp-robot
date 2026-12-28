"""
Records the sim lamp to an mp4 (needs ffmpeg on PATH). Run normal robot code, then save:

    rec = Recorder("demos/poses/nod.mp4")
    rec.label("nod")
    run(gesture_steps(rec.robot, NOD))
    rec.save()

Time is fake: every sleep in the robot code adds video frames instead of waiting.
"""
import re
import subprocess
import sys
from array import array
from concurrent.futures import ProcessPoolExecutor
from itertools import groupby
from pathlib import Path

import numpy as np
import pybullet as p
import pybullet_data
import trimesh

ROOT = Path(__file__).parent.parent
sys.path.insert(0, str(ROOT / "robot"))

import base  # noqa: E402
import motion  # noqa: E402
from kinematics import fk  # noqa: E402

p.GUI = p.DIRECT  # SimRobot opens a window, draw without one instead
from sim_robot import URDF, SimRobot  # noqa: E402

FPS = 25
W, H = 960, 540
ROD = 0.6     # m, length of the green rod
RING_X, RING_RADIUS = 0.036, 0.0315  # m, the LEDs on the front of the head: middle of a 72 mm ring with a 54 mm hole
ROOM = 0.45   # how bright the room is without the lamp
WORKERS = 6   # frames drawn at the same time

VIDEO_URDF = URDF.with_name("lamp_video.urdf")  # same lamp with less detail, 3x faster to draw
DETAIL = 0.001  # m, smaller details than this are merged

CLOSE = dict(target=(0.02, 0, 0.17), distance=0.75, yaw=35, pitch=-15)  # the lamp alone
WIDE = dict(target=(0.18, 0, 0.22), distance=1.2, yaw=60, pitch=-28)    # room for the ball


def make_video_model() -> None:
    """write VIDEO_URDF, unless it's newer than the real model"""
    text = URDF.read_text(encoding="utf-8")
    meshes = [URDF.parent / name for name in re.findall(r'<visual>.*?filename="(.+?)"', text)]
    if VIDEO_URDF.exists() and VIDEO_URDF.stat().st_mtime > max(f.stat().st_mtime for f in [URDF, *meshes]):
        return

    folder = URDF.parent / "meshes" / "video"
    folder.mkdir(exist_ok=True)
    for file in meshes:
        mesh = trimesh.load(file, force="mesh")
        grid = np.round(mesh.vertices / DETAIL).astype(int)
        _, first, new = np.unique(grid, axis=0, return_index=True, return_inverse=True)  # one corner per grid cell
        a, b, c = new.ravel()[mesh.faces].T
        faces = np.stack([a, b, c], axis=1)[(a != b) & (b != c) & (c != a)]  # drop triangles that shrank to nothing
        trimesh.Trimesh(mesh.vertices[first], faces, process=False).export(folder / file.name)
        text = text.replace(file.relative_to(URDF.parent).as_posix(), f"meshes/video/{file.name}")
    VIDEO_URDF.write_text(text, encoding="utf-8")


class Recorder:
    def __init__(self, path, camera=CLOSE):
        self.path = ROOT / path
        self.camera = camera
        make_video_model()
        self.robot = SimRobot(VIDEO_URDF)  # starts asleep
        self.ball = None         # (x, y, z): draws a red ball, and a green rod where the head looks
        self.now = 0.0
        self.frames = []         # (joint angles, ball, light) of every frame
        self.labels = []         # (first frame, text)
        self.snaps = []          # frames for the screenshots
        motion.time = base.time = self  # stands in for the time module

    def monotonic(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds
        while len(self.frames) < round(self.now * FPS, 6):
            ball = None if self.ball is None else tuple(self.ball)
            light = self.robot.light
            light = None if light is None else tuple(map(tuple, np.round(light, 2)))
            self.frames.append((tuple(self.robot.read_joints()), ball, light))

    def label(self, text: str) -> None:
        """text in the corner from here on"""
        self.labels.append((len(self.frames), text))

    def snap(self) -> None:
        """put this moment in a picture next to the video"""
        self.snaps.append(len(self.frames) - 1)

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        ffmpeg = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
             "-r", str(FPS), "-i", "-", "-vf", self._label_filter(),
             "-c:v", "libx264", "-pix_fmt", "yuv420p", str(self.path)], stdin=subprocess.PIPE)

        shots = [(frame, len(list(same))) for frame, same in groupby(self.frames)]  # draw a still lamp only once
        with ProcessPoolExecutor(WORKERS) as pool:
            images = pool.map(draw, [(*frame, self.camera) for frame, _ in shots])
            for image, (_, count) in zip(images, shots):
                ffmpeg.stdin.write(image * count)

        ffmpeg.stdin.close()
        if ffmpeg.wait() != 0:
            raise RuntimeError("ffmpeg failed")
        if self.snaps:
            pick = "+".join(f"eq(n,{n})" for n in self.snaps)
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(self.path), "-frames:v", "1", "-vf",
                            f"select='{pick}',scale=640:-1,tile=2x{(len(self.snaps) + 1) // 2}",
                            str(self.path.with_suffix(".png"))], check=True)
        p.disconnect()
        print(f"saved {self.path} ({len(self.frames) / FPS:.1f} s)", flush=True)

    def _label_filter(self) -> str:
        ends = [start for start, _ in self.labels[1:]] + [len(self.frames)]
        parts = []
        for (start, text), end in zip(self.labels, ends):
            text = text.replace(":", "\\:").replace("'", "\u2019")  # both mean something to ffmpeg
            parts.append(f"drawtext=fontfile='C\\:/Windows/Fonts/arial.ttf':text='{text}':x=20:y=20:fontsize=26"
                         f":fontcolor=white:box=1:boxcolor=black@0.5:boxborderw=8:enable='gte(n,{start})*lt(n,{end})'")
        return ",".join(parts) or "null"


scene = {}  # each drawing process loads the lamp once and keeps it here


def draw(job) -> bytes:
    """one frame as raw rgb"""
    q, ball, light, camera = job
    if not scene:
        scene["robot"] = SimRobot(VIDEO_URDF)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.loadURDF("plane.urdf")
    scene["robot"]._send(q)

    if ball is not None:
        if "ball" not in scene:
            scene["ball"] = p.createMultiBody(baseVisualShapeIndex=p.createVisualShape(
                p.GEOM_SPHERE, radius=0.025, rgbaColor=[1, 0.1, 0.1, 1]))
            scene["rod"] = p.createMultiBody(baseVisualShapeIndex=p.createVisualShape(
                p.GEOM_CYLINDER, radius=0.004, length=ROD, rgbaColor=[0.1, 0.9, 0.2, 1]))
        pos, R = fk(q)[5]
        look = R[:, 0]
        tilt = p.getQuaternionFromAxisAngle([-look[1], look[0], 0], np.arccos(look[2]))  # up -> look
        p.resetBasePositionAndOrientation(scene["ball"], ball, [0, 0, 0, 1])
        p.resetBasePositionAndOrientation(scene["rod"], (pos + look * ROD / 2).tolist(), tilt)
    elif "ball" in scene:  # the ball is gone: put both under the floor
        for name in ("ball", "rod"):
            p.resetBasePositionAndOrientation(scene[name], [0, 0, -5], [0, 0, 0, 1])

    view = p.computeViewMatrixFromYawPitchRoll(
        camera["target"], camera["distance"], camera["yaw"], camera["pitch"], roll=0, upAxisIndex=2)
    proj = p.computeProjectionMatrixFOV(fov=45, aspect=W / H, nearVal=0.05, farVal=10)
    _, _, image, depth, _ = p.getCameraImage(W, H, view, proj, renderer=p.ER_TINY_RENDERER)
    image = np.frombuffer(bytes(image), np.uint8).reshape(H, W, 4)[:, :, :3]  # they come as tuples, bytes() is quick
    if light is not None:
        image = shine(image, np.array(array("f", depth)).reshape(H, W), view, proj, q, np.array(light))
    return image.tobytes()


def shine(image, depth, view, proj, q, light):
    """darken the room, then add the light of the LED ring. shows where it points, not how bright it really is"""
    view, proj = (np.reshape(m, (4, 4), order="F") for m in (view, proj))
    pos, R = fk(q)[5]
    ring = pos + R @ [RING_X, 0, 0]

    # where every pixel is in the world, measured from the ring. x, y, z apart and float32: 5x faster
    x = ((np.arange(W, dtype=np.float32) + 0.5) / W * 2 - 1)[None, :]
    y = (1 - (np.arange(H, dtype=np.float32) + 0.5) / H * 2)[:, None]
    back = np.linalg.inv(proj @ view).astype(np.float32)
    ax, ay, az, aw = (row[0] * x + row[1] * y + row[2] * (2 * depth - 1) + row[3] for row in back)
    ax, ay, az = (a / aw - r for a, r in zip((ax, ay, az), ring.astype(np.float32)))

    # a soft cone in front of the head, weaker further away
    distance = np.sqrt(ax * ax + ay * ay + az * az)
    look = R[:, 0].astype(np.float32)
    cone = np.clip(((ax * look[0] + ay * look[1] + az * look[2]) / distance - 0.5) / 0.4, 0, 1)
    glow = cone * np.minimum(1, (0.3 / distance) ** 2)
    color = 1.1 * light.mean(axis=0).astype(np.float32)
    image = image * (ROOM + glow[..., None] * color)

    eye = np.linalg.inv(view)[:3, 3]
    if (eye - ring) @ R[:, 0] > 0:  # the camera sees the front of the ring
        for i, color in enumerate(light):
            a = 2 * np.pi * i / len(light)
            led = pos + R @ [RING_X, RING_RADIUS * np.sin(a), RING_RADIUS * np.cos(a)]
            cx, cy, cz, cw = proj @ view @ [*led, 1]
            px, py = (cx / cw + 1) / 2 * W, (1 - cy / cw) / 2 * H
            size = 0.0035 / cw * proj[1, 1] * H / 2
            rows, cols = (slice(max(0, int(c - size)), max(0, int(c + size) + 1)) for c in (py, px))  # only near the LED
            v, u = np.mgrid[rows, cols] + 0.5
            seen = (cz / cw + 1) / 2 < depth[rows, cols] + 0.0005  # not behind something
            dot = (u - px) ** 2 + (v - py) ** 2 < size ** 2
            image[rows, cols][dot & seen] = 40 + 215 * np.sqrt(color)
    return np.clip(image, 0, 255).astype(np.uint8)
