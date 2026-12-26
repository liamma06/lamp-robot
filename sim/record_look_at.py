"""
Renders look_at tests from the sim into demos/posture/look_at_tests_<posture>.mp4 (needs ffmpeg on PATH).
Red ball = target, green rod = where the head is looking (should pass through the ball).

Run from the repo root:  sim/.venv/Scripts/python.exe sim/record_look_at.py [BC|C|Cup]   (default C)
"""
import subprocess
import sys
from pathlib import Path

import numpy as np
import pybullet as p
import pybullet_data

ROOT = Path(__file__).parent.parent
sys.path.insert(0, str(ROOT / "robot"))

import base  # noqa: E402
import motion  # noqa: E402
from kinematics import fk  # noqa: E402
from look_at import look_at, FOV_HALF, MAX_ROLL  # noqa: E402

p.GUI = p.DIRECT  # SimRobot opens a GUI; render headless instead
from sim_robot import SimRobot  # noqa: E402

FPS = 30
W, H = 960, 540

# arm postures to try (degrees J1..J6), see demos/posture/posture_options.png
POSTURES = {
    "BC": [0, -10, 8, 0, 0, 0],
    "C":  [0, -20, 15, 0, 0, 0],
    "Cup": [0, -30, 60, 0, 0, 0],
}
OUT_DIR = ROOT / "demos" / "posture"

# (label, target xyz in metres from the base)
# glances work when looking clearly down (desk) or up (face); level targets make the body turn
TESTS = [
    ("1 desk ahead",                  (0.50, 0.00, 0.02)),
    ("2 desk - glance left",          (0.50, 0.13, 0.02)),
    ("3 desk ahead",                  (0.50, 0.00, 0.02)),
    ("4 desk - glance right",         (0.50, -0.13, 0.02)),
    ("5 face ahead - out of view",    (0.55, 0.00, 0.60)),
    ("6 face - glance left",          (0.55, 0.15, 0.60)),
    ("7 face ahead",                  (0.55, 0.00, 0.60)),
    ("8 face - glance right",         (0.55, -0.15, 0.60)),
    ("9 level ahead",                 (0.60, 0.00, 0.25)),
    ("10 level left - body turns",    (0.60, 0.16, 0.25)),
    ("11 45deg left - out of view",   (0.42, 0.42, 0.30)),
]


class FakeTime:
    """stands in for the time module inside motion.py and base.py: every sleep = 1 video frame"""
    def __init__(self, on_frame):
        self.now = 0.0
        self.on_frame = on_frame

    def monotonic(self):
        return self.now

    def sleep(self, dt):
        self.now += dt
        self.on_frame()


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "C"
    POSTURE = list(np.radians(POSTURES[name]))
    OUT_DIR.mkdir(exist_ok=True)
    video = OUT_DIR / f"look_at_tests_{name}.mp4"

    robot = SimRobot()
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.loadURDF("plane.urdf")

    ball = p.createMultiBody(baseVisualShapeIndex=p.createVisualShape(
        p.GEOM_SPHERE, radius=0.025, rgbaColor=[1, 0.1, 0.1, 1]))
    ROD = 0.6
    rod = p.createMultiBody(baseVisualShapeIndex=p.createVisualShape(
        p.GEOM_CYLINDER, radius=0.004, length=ROD, rgbaColor=[0.1, 0.9, 0.2, 1]))

    view = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[0.22, 0, 0.3], distance=1.15, yaw=50, pitch=-18, roll=0, upAxisIndex=2)
    proj = p.computeProjectionMatrixFOV(fov=45, aspect=W / H, nearVal=0.05, farVal=10)

    # ffmpeg: raw frames in, labels drawn per test, mp4 out
    labels = []  # (start_s, end_s, text)
    frames = [0]

    def render():
        pos, R = fk(robot.read_joints())[5]
        fwd = R[:, 0]
        z = np.array([0, 0, 1.0])
        axis = np.cross(z, fwd)
        angle = np.arccos(np.clip(z @ fwd, -1, 1))
        quat = p.getQuaternionFromAxisAngle(axis if np.linalg.norm(axis) > 1e-9 else [1, 0, 0], angle)
        p.resetBasePositionAndOrientation(rod, (pos + fwd * ROD / 2).tolist(), quat)

        img = p.getCameraImage(W, H, view, proj, renderer=p.ER_TINY_RENDERER)[2]
        rgb = np.reshape(np.array(img, dtype=np.uint8), (H, W, 4))[:, :, :3]
        raw.append(rgb.tobytes())
        frames[0] += 1

    raw = []
    motion.time = base.time = FakeTime(render)
    motion.RATE = FPS

    robot._send(POSTURE)  # jump straight to the start pose
    summary = []
    for label, target in TESTS:
        start = frames[0] / FPS
        p.resetBasePositionAndOrientation(ball, target, [0, 0, 0, 1])
        for _ in range(int(0.4 * FPS)):  # pause: see the new target first
            render()
        how = look_at(robot, target, duration=1.0)
        for _ in range(int(0.8 * FPS)):  # hold: check the aim
            render()
        labels.append((start, frames[0] / FPS, label))

        q = robot.read_joints()
        pos, R = fk(q)[5]
        to_target = np.array(target) - pos
        err = np.degrees(np.arccos(np.clip(R[:, 0] @ to_target / np.linalg.norm(to_target), -1, 1)))
        summary.append((label, target, how, np.degrees(q), err))
        print(f"{label:32s} {how:6s} aim error {err:5.2f} deg")

    font = "C\\:/Windows/Fonts/arial.ttf"
    draw = ",".join(
        f"drawtext=fontfile='{font}':text='{text}':x=20:y=20:fontsize=30:fontcolor=white"
        f":box=1:boxcolor=black@0.5:boxborderw=8:enable='between(t,{a:.3f},{b:.3f})'"
        for a, b, text in labels)
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-vf", draw,
           "-c:v", "libx264", "-pix_fmt", "yuv420p", str(video)]
    subprocess.run(cmd, input=b"".join(raw), check=True)

    # results table next to the video
    lines = [f"# look_at tests: posture {name}", "",
             f"Video: `look_at_tests_{name}.mp4`. Posture J2/J3 = {np.degrees(POSTURE[1]):.0f}/{np.degrees(POSTURE[2]):.0f} deg, "
             f"FOV half = {np.degrees(FOV_HALF):.0f} deg, max glance roll = {np.degrees(MAX_ROLL):.0f} deg. Red ball = target, green rod = head forward (+x).", "",
             "| Test | Target (m) | How | J1 | J4 | J5 | J6 | Aim error |",
             "|---|---|---|---|---|---|---|---|"]
    for label, target, how, qd, err in summary:
        lines.append(f"| {label} | {target} | {how} | {qd[0]:.0f} | {qd[3]:.0f} | {qd[4]:.0f} | {qd[5]:.0f} | {err:.2f} deg |")
    (OUT_DIR / f"look_at_tests_{name}.md").write_text("\n".join(lines) + "\n")
    print(f"saved {video} ({frames[0]} frames)")


if __name__ == "__main__":
    main()
