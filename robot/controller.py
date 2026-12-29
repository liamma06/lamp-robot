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
        if target is None:
            yield True
        else:
            yield tracker.update(target) == "hold"


class MotionController:
    def __init__(self, robot):
        self.robot = robot
        self.light = Light(robot)  # on whenever the lamp is awake
        self.error = None       # why it stopped
        self.todo = deque()     # moves that finish, done in order: (name, its steps)
        self.background = None  # what it does when todo is empty: (name, function, what to give it). None = off
        self.staying = None     # the background's steps while it runs
        self.arrived = True     # False while hold or follow is still on its way
        self.lock = threading.RLock()  # commands come from other threads than the loop
        self.running = False

    # ---- commands ----

    def hold(self, pose: list[float] = POSTURE) -> None:
        """stay at pose (radians). wakes the lamp if it's asleep"""
        pose = self.robot.clamp(pose)
        self._set_background("hold", hold_steps, pose)

    def follow(self, find) -> None:
        """keep looking at a moving point. find() returns (x, y, z) in metres, or None if it's gone.
        it runs 50 times a second, so it must be quick. wakes the lamp if it's asleep"""
        self._set_background("follow", follow_steps, find)

    def play(self, name: str) -> None:
        """add a gesture from poses.py to the to-do list"""
        if name not in GESTURES:
            raise ValueError(f"no gesture called {name}. pick from: {', '.join(GESTURES)}")
        with self.lock:
            if self.background is None:
                raise RuntimeError(f"can't {name}, the lamp is {self.doing}. call hold() or follow() first")
            self.todo.append((name, gesture_steps(self.robot, GESTURES[name])))

    def stop(self) -> None:
        """drop all gestures, also a half finished one, and go back to hold or follow"""
        with self.lock:
            self.todo = deque(move for move in self.todo if move[0] not in GESTURES)

    def sleep(self) -> None:
        """drop everything, fold down and turn off"""
        with self.lock:
            if self.doing in ("asleep", "going to sleep"):
                return
            self.background = self.staying = self.error = None
            self.todo = deque([("going to sleep", rest_steps(self.robot))])

    @property
    def doing(self) -> str:
        """asleep, waking, hold, follow, a gesture name, going to sleep or stopped"""
        with self.lock:
            if self.todo:
                return self.todo[0][0]
            if self.background:
                return self.background[0]
            return "stopped" if self.error else "asleep"

    @property
    def busy(self) -> bool:
        """True until everything on the to-do list is done"""
        return bool(self.todo)

    # ---- the loop ----

    def tick(self) -> None:
        """one small step of whatever the lamp is doing, and of the light"""
        with self.lock:
            try:
                self._move()
            except Exception as e:  # don't let one bad move kill the loop. the torque stays on, so the lamp holds still
                logging.exception("stopped during %s", self.doing)
                self.todo.clear()
                self.background = self.staying = None
                self.error, self.arrived = e, True
            self.light.on = self.doing not in ("asleep", "going to sleep")
            self.light.step()

    def _move(self) -> None:
        if self.todo:
            self.staying = None  # hold or follow starts again from wherever this ends
            name, steps = self.todo[0]
            if next(steps, "done") == "done":
                self.todo.popleft()
            self.arrived = not self.todo and not self.background
        elif self.background:
            if self.staying is None:
                name, function, argument = self.background
                self.staying = function(self.robot, argument)
            self.arrived = next(self.staying) is True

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

    def _set_background(self, *background) -> None:
        with self.lock:
            if self.background is None:
                self.todo = deque([("waking", wake_steps(self.robot))])
            self.background, self.staying = background, None
            self.arrived, self.error = False, None
