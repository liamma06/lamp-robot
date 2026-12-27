"""
Type to the lamp and watch it in the sim window. Run from the repo root:

    sim/.venv/Scripts/python.exe sim/talk.py

Type "help" for the words it knows, "quit" to stop.
"""
import os
import queue
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pybullet as p

sys.path.insert(0, str(Path(__file__).parent.parent / "robot"))

from actions import Actions  # noqa: E402
from controller import MotionController  # noqa: E402
from kinematics import fk  # noqa: E402
from motion import RATE  # noqa: E402
from pretend_ai import REPLIES, answer  # noqa: E402
from pretend_room import pretend_room  # noqa: E402
from sim_robot import SimRobot  # noqa: E402
from poses import GESTURES  # noqa: E402
from words import PHRASES, understand  # noqa: E402


class Glow:
    """the light in the sim window: a coloured spot on the desk and a coloured ring on the head"""

    def __init__(self):
        def disc(radius, height):
            return p.createMultiBody(baseVisualShapeIndex=p.createVisualShape(
                p.GEOM_CYLINDER, radius=radius, length=height, rgbaColor=[0, 0, 0, 0]))
        self.spot, self.ring = disc(0.16, 0.001), disc(0.036, 0.002)
        self.shown = {}

    def paint(self, body, color):
        """changing a colour is slow, so only when it's different"""
        color = [round(c, 2) for c in color]
        if self.shown.get(body) != color:
            p.changeVisualShape(body, -1, rgbaColor=color)
            self.shown[body] = color

    def draw(self, robot):
        color = np.zeros(3) if robot.light is None else robot.light.mean(axis=0)
        level = color.max()
        shade = (color / level if level else color).tolist()
        pos, R = fk(robot.read_joints())[5]
        look = R[:, 0]

        front = p.getQuaternionFromAxisAngle([-look[1], look[0], 0], np.arccos(look[2]))
        p.resetBasePositionAndOrientation(self.ring, (pos + 0.037 * look).tolist(), front)
        self.paint(self.ring, [*shade, min(1, 1.5 * level)])

        on_desk = look[2] < -0.2
        spot = pos - look * pos[2] / look[2] if on_desk else [0, 0, -1]
        p.resetBasePositionAndOrientation(self.spot, [spot[0], spot[1], 0.001 if on_desk else -1], [0, 0, 0, 1])
        self.paint(self.spot, [*shade, 0.8 * level])


def main():
    robot = SimRobot()
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
    p.resetDebugVisualizerCamera(0.9, 65, -20, [0.15, 0, 0.12])
    motion = MotionController(robot)
    actions = Actions(motion, pretend_room())
    glow = Glow()

    typed = queue.Queue()  # input() waits, so it gets its own thread
    def read():
        for line in sys.stdin:
            typed.put(line.strip())
        typed.put("quit")
    threading.Thread(target=read, daemon=True).start()

    print('type to the lamp, like "wake up", "brighter" or "look left and nod". "help" shows more', flush=True)
    steps, tick, due = iter(()), 0, time.monotonic()
    while p.isConnected():
        busy = next(steps, "done") != "done"
        text = "" if typed.empty() or (typed.queue[0] == "quit" and busy) else typed.get()
        if text == "quit":
            break
        if text == "help":
            print("words:", ", ".join([*PHRASES, *GESTURES, *(f"look at {t}" for t in actions.targets)]), "\npretend AI:", " | ".join(REPLIES), flush=True)
        elif text:
            commands = understand(text, actions.state()) or answer(text)
            if commands is None:
                print("  I don't know that yet. this is where the AI comes in", flush=True)
            else:
                print("  " + ", ".join(f"{name}({', '.join(f'{k}={v}' for k, v in args.items())})"
                                       for name, args in commands), flush=True)
                steps = actions.start(commands)
                try:
                    next(steps, None)
                except RuntimeError as e:  # like nodding while asleep
                    print(" ", e, flush=True)
        motion.tick()
        tick += 1
        if tick % 3 == 0:
            glow.draw(robot)
        now = time.monotonic()
        due = max(due + 1 / RATE, now)  # if it's late, carry on from now instead of rushing
        time.sleep(due - now)


if __name__ == "__main__":
    try:
        main()
    except p.error as e:  # what closing the window looks like from here
        print(f"the sim window closed ({e})", flush=True)
    os._exit(0)  # a normal exit can hang on the closed window or on the thread that waits for typing
