"""
Records the sim lamp to an mp4 (needs ffmpeg on PATH). Run normal robot code, then save:

    rec = Recorder("demos/poses/nod.mp4")
    rec.label("nod")
    gesture(rec.robot, NOD)
    rec.save()

Time is fake: every sleep in the robot code adds video frames instead of waiting.
"""
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import groupby
from pathlib import Path

import numpy as np
import pybullet as p
import pybullet_data

ROOT = Path(__file__).parent.parent
sys.path.insert(0, str(ROOT / "robot"))

import base  # noqa: E402
import motion  # noqa: E402
from kinematics import fk  # noqa: E402

p.GUI = p.DIRECT  # SimRobot opens a window, draw without one instead
from sim_robot import SimRobot  # noqa: E402

FPS = 25
W, H = 960, 540
ROD = 0.6     # m, length of the green rod
RING_X, RING_RADIUS = 0.036, 0.0315  # m, the LEDs on the front of the head: middle of a 72 mm ring with a 54 mm hole
ROOM = 0.45   # how bright the room is without the lamp
WORKERS = 6   # frames drawn at the same time

CLOSE = dict(target=(0.02, 0, 0.17), distance=0.75, yaw=35, pitch=-15)  # the lamp alone
WIDE = dict(target=(0.18, 0, 0.22), distance=1.2, yaw=60, pitch=-28)    # room for the ball


class Recorder:
    def __init__(self, path, camera=CLOSE):
        self.path = ROOT / path
        self.camera = camera
        self.robot = SimRobot()  # starts asleep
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
        scene["robot"] = SimRobot()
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
    image = np.reshape(np.array(image, dtype=np.uint8), (H, W, 4))[:, :, :3]
    if light is not None:
        image = shine(image, np.reshape(depth, (H, W)), view, proj, q, np.array(light))
    return image.tobytes()


def shine(image, depth, view, proj, q, light):
    """darken the room, then add the light of the LED ring. shows where it points, not how bright it really is"""
    view, proj = (np.reshape(m, (4, 4), order="F") for m in (view, proj))
    pos, R = fk(q)[5]
    ring = pos + R @ [RING_X, 0, 0]

    # where every pixel is in the world
    x, y = np.meshgrid((np.arange(W) + 0.5) / W * 2 - 1, 1 - (np.arange(H) + 0.5) / H * 2)
    points = np.stack([x, y, 2 * depth - 1, np.ones_like(x)], axis=-1) @ np.linalg.inv(proj @ view).T
    away = points[..., :3] / points[..., 3:] - ring

    # a soft cone in front of the head, weaker further away
    distance = np.linalg.norm(away, axis=-1)
    cone = np.clip((away @ R[:, 0] / distance - 0.5) / 0.4, 0, 1)
    glow = cone * np.minimum(1, (0.3 / distance) ** 2)
    image = image * (ROOM + 1.1 * glow[..., None] * light.mean(axis=0))

    eye = np.linalg.inv(view)[:3, 3]
    if (eye - ring) @ R[:, 0] > 0:  # the camera sees the front of the ring
        for i, color in enumerate(light):
            a = 2 * np.pi * i / len(light)
            led = pos + R @ [RING_X, RING_RADIUS * np.sin(a), RING_RADIUS * np.cos(a)]
            cx, cy, cz, cw = proj @ view @ [*led, 1]
            px, py = (cx / cw + 1) / 2 * W, (1 - cy / cw) / 2 * H
            size = 0.0035 / cw * proj[1, 1] * H / 2
            seen = (cz / cw + 1) / 2 < depth + 0.0005  # not behind something
            dot = ((x + 1) / 2 * W - px) ** 2 + ((1 - y) / 2 * H - py) ** 2 < size ** 2
            image[dot & seen] = 40 + 215 * np.sqrt(color)
    return np.clip(image, 0, 255).astype(np.uint8)
