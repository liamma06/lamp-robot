"""
Remakes the videos in demos/poses/. Run from the repo root:

    sim/.venv/Scripts/python.exe sim/make_demos.py            all of them
    sim/.venv/Scripts/python.exe sim/make_demos.py nod track  just these

To add one: write a function here and add it to DEMOS.
"""
import sys

import numpy as np

from record import CLOSE, WIDE, Recorder  # also puts robot/ on the path
from controller import MotionController
from motion import gesture, move_to, rest, wake
from poses import NOD, POSTURE, SHAKE
from track import Tracker


def nod():
    rec = Recorder("demos/poses/nod.mp4", camera={**CLOSE, "yaw": 20, "pitch": -10})
    rec.robot._send(POSTURE)
    rec.sleep(0.5)
    gesture(rec.robot, NOD)
    rec.sleep(0.5)
    rec.save()


def shake():
    rec = Recorder("demos/poses/shake.mp4", camera={**CLOSE, "yaw": 60, "pitch": -20})
    rec.robot._send(POSTURE)
    rec.sleep(0.5)
    gesture(rec.robot, SHAKE)
    rec.sleep(0.5)
    rec.save()


def wake_rest():
    rec = Recorder("demos/poses/wake_rest.mp4")
    rec.label("off (resting)")
    rec.sleep(0.6)
    rec.label("wake()")
    wake(rec.robot)
    rec.sleep(0.6)
    for name, pose in (("A", [60, -20, 15, 0, 20, 0]), ("B", [-40, -40, 45, 25, -10, 20])):
        rec.label(f"move to pose {name}")
        move_to(rec.robot, np.radians(pose).tolist(), 1.0)
        rec.sleep(0.6)
    rec.label("rest() from pose B")
    rest(rec.robot)
    rec.sleep(1.0)
    rec.save()


def track():
    def at(angle, up):
        """ball `angle` degrees to the left, `up` metres high"""
        return 0.5 * np.cos(np.radians(angle)), 0.5 * np.sin(np.radians(angle)), up

    arc = 60 * np.sin(np.linspace(0, 2 * np.pi, 400))
    steps = [
        ("ball still: aims, then holds", [at(0, 0.05)] * 75),
        ("ball moves in an arc: follows", [at(a, 0.05 + 0.5 * np.sin(np.radians(a)) ** 2) for a in arc]),
        ("tiny wobble: stays still", [at(0.6 * np.sin(i / 3), 0.05) for i in range(100)]),
        ("ball jumps to the side: turns once", [at(90, 0.3)] * 125),
    ]

    rec = Recorder("demos/poses/track.mp4", camera=WIDE)
    rec.robot._send(POSTURE)
    tracker = Tracker(rec.robot)
    for text, balls in steps:
        rec.label(text)
        for rec.ball in balls:
            tracker.update(rec.ball)
            rec.sleep(0.02)
    rec.save()


def companion():
    """the controller switching between being a lamp and looking at you"""
    desk = np.radians([0, -20, 15, 0, 24, 0]).tolist()

    def face():
        """someone sitting to the left, swaying a bit"""
        return 0.45, 0.3 + 0.06 * np.sin(2 * rec.now), 0.4

    rec = Recorder("demos/poses/companion.mp4", camera=WIDE)
    motion = MotionController(rec.robot)

    def show(text, seconds, find=lambda: None):
        rec.label(text)
        for _ in range(round(seconds * 50)):
            rec.ball = find()
            motion.tick()
            rec.sleep(0.02)

    show("asleep", 0.6)
    motion.hold(desk)
    show("hold(desk): wakes up, lights the desk", 4)
    motion.play("nod")
    show("play(nod): nods, then back to the desk", 3)
    motion.follow(lambda: rec.ball)
    show("follow(face): looks at you", 4, find=face)
    motion.hold(desk)
    show("hold(desk): back to being a lamp", 2.5)
    motion.play("nod")
    show("play(nod)", 0.5)
    motion.sleep()
    show("sleep(): drops the nod, folds down", 5)
    rec.save()


DEMOS = {f.__name__: f for f in (nod, shake, wake_rest, track, companion)}

if __name__ == "__main__":
    names = sys.argv[1:] or list(DEMOS)
    unknown = [n for n in names if n not in DEMOS]
    if unknown:
        sys.exit(f"no demo called {', '.join(unknown)}. pick from: {', '.join(DEMOS)}")
    for name in names:
        DEMOS[name]()
