"""
The one place that moves the lamp. Tell it what to do, every call returns straight away:

    motion = MotionController(robot)
    motion.start()
    motion.hold()               # wake up and be a lamp
    motion.play("nod")          # then back to holding
    motion.follow(find_face)    # keep looking at whatever find_face() returns
    motion.light.set(warmth=0.9)
    motion.sleep()

hold and follow are what the lamp does whenever its to-do list is empty.
"""
import logging
import threading
import time
from collections import deque

import numpy as np

from light import Light
from motion import RATE, gesture_steps, move_steps, rest_steps, wake_steps
from poses import GESTURES, POSTURE
from track import Tracker


def hold_steps(robot, pose):
    """glide to pose and stay there. yields True once it's there"""
    there = np.allclose(robot.read_joints(), pose, atol=0.05)
    yield from move_steps(robot, pose, 0 if there else 1.0)  # after a nod it's already there: no need to wait
    while True:
        yield True


def follow_steps(robot, find):
    """keep looking at the point find() returns, stay still while it returns None. yields True when it's there"""
    tracker = Tracker(robot)
    while True:
        target = find()
        yield target is None or tracker.update(target) == "hold"


class MotionController:
    # a task is (name, function that starts its steps)

    def __init__(self, robot):
        self.robot = robot
        self.light = Light(robot)  # on whenever the lamp is awake
        self.doing = "asleep"   # "asleep", "waking", "hold", "follow", a gesture name, "going to sleep" or "stopped"
        self.error = None       # why it stopped
        self.todo = deque()     # tasks that finish, done in order
        self.background = None  # task that never finishes, runs when todo is empty. None = off
        self.job = None         # steps of the running task
        self.in_background = True
        self.arrived = True     # False while hold or follow is still on its way
        self.lock = threading.RLock()  # commands come from other threads than the loop
        self.running = False

    # ---- commands ----

    def hold(self, pose: list[float] = POSTURE) -> None:
        """stay at pose (radians). wakes the lamp if it's asleep"""
        pose = self.robot.clamp(pose)
        self._set_background("hold", lambda: hold_steps(self.robot, pose))

    def follow(self, find) -> None:
        """keep looking at a moving point. find() returns (x, y, z) in metres, or None if it's gone.
        it runs 50 times a second, so it must be quick. wakes the lamp if it's asleep"""
        self._set_background("follow", lambda: follow_steps(self.robot, find))

    def play(self, name: str) -> None:
        """add a gesture from poses.py to the to-do list"""
        if name not in GESTURES:
            raise ValueError(f"no gesture called {name}. pick from: {', '.join(GESTURES)}")
        with self.lock:
            if self.background is None:
                raise RuntimeError(f"can't {name}, the lamp is {self.doing}. call hold() or follow() first")
            self.todo.append((name, lambda: gesture_steps(self.robot, GESTURES[name])))

    def stop(self) -> None:
        """drop all gestures, also a half finished one, and go back to hold or follow"""
        with self.lock:
            self.todo = deque(task for task in self.todo if task[0] not in GESTURES)
            if self.doing in GESTURES:
                self.job = None

    def sleep(self) -> None:
        """drop everything, fold down and turn off"""
        with self.lock:
            if self.background is None and self.doing != "stopped":
                return  # already asleep or on its way
            self.background = None
            self._start_now("going to sleep", lambda: rest_steps(self.robot))

    @property
    def busy(self) -> bool:
        """True until everything on the to-do list is done"""
        with self.lock:
            return bool(self.todo) or (self.job is not None and not self.in_background)

    # ---- the loop ----

    def tick(self) -> None:
        """one small step of whatever the lamp is doing, and of the light"""
        with self.lock:
            self._move()
            self.light.on = self.background is not None or self.doing == "stopped"
            self.light.step()

    def _move(self) -> None:
        if self.todo and self.in_background:
            self.job = None  # there's something to do: leave the background task

        if self.job is None:
            self.in_background = not self.todo
            task = self.todo.popleft() if self.todo else self.background
            if task is None:
                return
            self.doing, steps = task
            self.job = steps()
            self.arrived = False

        try:
            self.arrived = next(self.job) is True
        except StopIteration:
            self.job = None
            if self.background is None and not self.todo:
                self.doing, self.arrived = "asleep", True
        except Exception as e:  # don't let one bad task kill the loop. the torque stays on, so the lamp holds still
            logging.exception("stopped during %s", self.doing)
            self.todo.clear()
            self.job = self.background = None
            self.doing, self.error, self.arrived = "stopped", e, True

    def start(self) -> None:
        """run the loop in the background"""
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def close(self) -> None:
        """end the loop. doesn't fold the lamp down, call sleep() first for that"""
        self.running = False
        self.thread.join()

    def _loop(self) -> None:
        while self.running:
            started = time.monotonic()
            self.tick()
            time.sleep(max(0, 1 / RATE - (time.monotonic() - started)))

    def _set_background(self, name, steps) -> None:
        with self.lock:
            if self.background is None:
                self._start_now("waking", lambda: wake_steps(self.robot))
            elif self.in_background:
                self.job = None
            self.background = (name, steps)
            self.arrived = False
            self.error = None

    def _start_now(self, name, steps) -> None:
        """drop everything and do this task next"""
        self.todo = deque([(name, steps)])
        self.job = None
