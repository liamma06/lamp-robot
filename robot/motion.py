import time 
import numpy as np
from limits import MAX_SPEED

POSTURE = np.radians([0, -20, 15, 0, 0, 0]).tolist()          # awake (option C in test_videos/posture_options.png)
RESTING = np.radians([0, 45.4, -38.9, 0, -20, 0]).tolist()    # torque off, arms touching. just past the joint limits

RATE = 50 #ticks / s

def smoothstep(t: float) -> float:
    return (3 * t ** 2) - (2 * t ** 3)


def move_to(robot, target: list[float], duration: float) -> None:
    """Glides from the current pose to target (radians) over duration seconds."""
    start = robot.read_joints()

    #cap the joint that goes the furthest in min time 
    biggest = max(abs(b - a) for a, b in zip(start, target))
    min_duration = 1.5 * biggest / MAX_SPEED  
    duration = max(duration, min_duration)

    if duration == 0:   
        robot.write_joints(target)
        return

    t0 = time.monotonic()

    while True:
        t = min(1.0, (time.monotonic() - t0) / duration)   # 0 -> 1 through the move
        s = smoothstep(t)                                   # eased: slow, fast, slow

        pose = [a + (b - a) * s for a, b in zip(start, target)]
        robot.write_joints(pose)

        if t >= 1.0:
            break
        time.sleep(1 / RATE)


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
    """turn off: glide as close to RESTING as the limits allow, then torque off so the arms sink the rest"""
    move_to(robot, POSTURE, 1.0)  # the way down from here is clear
    move_to(robot, RESTING, 2.0)
    wait_until_still(robot)

    if not np.allclose(robot.read_joints(), robot.clamp(RESTING), atol=0.1):
        raise RuntimeError("didn't reach the resting pose, torque left on so the lamp doesn't drop")
    robot.set_torque(False)
