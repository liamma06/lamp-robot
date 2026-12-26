import time 
import numpy as np
from limits import MAX_SPEED, MIN_HEIGHT, REST_HEIGHT
from poses import POSTURE, RESTING

RATE = 50 #ticks / s

def smoothstep(t: float) -> float:
    return (3 * t ** 2) - (2 * t ** 3)


def move_to(robot, target: list[float], duration: float, min_height: float = MIN_HEIGHT) -> None:
    """Glides from the current pose to target (radians) over duration seconds."""
    start = robot.read_joints()

    #cap the joint that goes the furthest in min time 
    biggest = max(abs(b - a) for a, b in zip(start, target))
    min_duration = 1.5 * biggest / MAX_SPEED  
    duration = max(duration, min_duration)

    if duration == 0:   
        robot.write_joints(target, min_height)
        return

    t0 = time.monotonic()

    while True:
        t = min(1.0, (time.monotonic() - t0) / duration)   # 0 -> 1 through the move
        s = smoothstep(t)                                   # eased: slow, fast, slow

        pose = [a + (b - a) * s for a, b in zip(start, target)]
        robot.write_joints(pose, min_height)

        if t >= 1.0:
            break
        time.sleep(1 / RATE)


def gesture(robot, steps) -> None:
    """play a gesture from poses.py (NOD, SHAKE), starting from wherever the lamp is"""
    start = np.array(robot.read_joints())
    for offset, seconds in steps:
        move_to(robot, (start + np.radians(offset)).tolist(), seconds)


def wait_until_still(robot) -> None:
    """read the joints until they stop moving (3 s at most)"""
    last = robot.read_joints()
    for _ in range(30):
        time.sleep(0.1)
        q = robot.read_joints()
        if np.allclose(q, last, atol=0.005):
            return
        last = q


def wake(robot) -> None:
    """turn on: hold where the lamp really is, then glide to POSTURE"""
    robot._send(robot.read_joints())  # goal = real position first, so torque on doesn't make it jump
    robot.set_torque(True)
    move_to(robot, POSTURE, 2.0)


def rest(robot) -> None:
    """turn off: glide to RESTING, then torque off"""
    move_to(robot, POSTURE, 1.0)  # the way down from here is clear
    move_to(robot, RESTING, 2.0, REST_HEIGHT)  # the only move allowed below MIN_HEIGHT
    wait_until_still(robot)

    if not np.allclose(robot.read_joints(), robot.clamp(RESTING), atol=0.1):
        raise RuntimeError("didn't reach the resting pose, torque left on so the lamp doesn't drop")
    robot.set_torque(False)
