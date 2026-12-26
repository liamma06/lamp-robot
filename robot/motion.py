import time 
from limits import MAX_SPEED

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

    

    
