"""
The moves. Each *_steps function does one small step, then pauses at `yield`, so the
controller can do other things in between. move_to, gesture, wake and rest run all the
steps in a row and wait until the move is done.
"""
import time
import numpy as np
from limits import MAX_DT, MAX_SPEED, MIN_HEIGHT, REST_HEIGHT
from poses import POSTURE, RESTING

RATE = 50 #ticks / s

def smoothstep(t: float) -> float:
    return (3 * t ** 2) - (2 * t ** 3)


def run(steps) -> None:
    """do every step of a move, waiting in between"""
    for _ in steps:
        time.sleep(1 / RATE)


def move_steps(robot, target: list[float], duration: float, min_height: float = MIN_HEIGHT):
    """glide from the current pose to target (radians) over duration seconds"""
    start = robot.read_joints()

    #cap the joint that goes the furthest in min time 
    biggest = max(abs(b - a) for a, b in zip(start, target))
    min_duration = 1.5 * biggest / MAX_SPEED  
    duration = max(duration, min_duration)

    if duration == 0:   
        robot.write_joints(target, min_height)
        return

    done, last = 0.0, time.monotonic()  # seconds of the move done so far

    while True:
        now = time.monotonic()
        done += min(now - last, MAX_DT)                     # a hiccup pauses the move, it doesn't skip part of it
        last = now
        t = min(1.0, done / duration)                       # 0 -> 1 through the move
        s = smoothstep(t)                                   # eased: slow, fast, slow

        pose = [a + (b - a) * s for a, b in zip(start, target)]
        robot.write_joints(pose, min_height)

        if t >= 1.0:
            break
        yield


def gesture_steps(robot, steps):
    """play a gesture from poses.py (NOD, SHAKE), starting from wherever the lamp is"""
    start = np.array(robot.read_joints())
    for offset, seconds in steps:
        yield from move_steps(robot, (start + np.radians(offset)).tolist(), seconds)


def still_steps(robot):
    """read the joints every 0.1 s until they stop moving (3 s at most)"""
    last = robot.read_joints()
    for _ in range(30):
        for _ in range(RATE // 10):
            yield
        q = robot.read_joints()
        if np.allclose(q, last, atol=0.005):
            return
        last = q


def wake_steps(robot):
    """turn on: hold where the lamp really is, then glide to POSTURE"""
    robot._send(robot.read_joints())  # goal = real position first, so torque on doesn't make it jump
    robot.set_torque(True)
    yield from move_steps(robot, POSTURE, 2.0)


def rest_steps(robot):
    """turn off: glide to RESTING, then torque off"""
    yield from move_steps(robot, POSTURE, 1.0)  # the way down from here is clear
    yield from move_steps(robot, RESTING, 2.0, REST_HEIGHT)  # the only move allowed below MIN_HEIGHT
    yield from still_steps(robot)

    if not np.allclose(robot.read_joints(), robot.clamp(RESTING), atol=0.1):
        raise RuntimeError("didn't reach the resting pose, torque left on so the lamp doesn't drop")
    robot.set_torque(False)


def move_to(robot, target: list[float], duration: float, min_height: float = MIN_HEIGHT) -> None:
    run(move_steps(robot, target, duration, min_height))


def gesture(robot, steps) -> None:
    run(gesture_steps(robot, steps))


def wake(robot) -> None:
    run(wake_steps(robot))


def rest(robot) -> None:
    run(rest_steps(robot))
