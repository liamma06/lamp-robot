import numpy as np
from kinematics import JOINTS, fk, rot
from limits import clamp
from motion import move_steps, run

FOV_HALF = np.radians(30)  # camera half field of view: a target inside is already "seen"
MAX_ROLL = np.radians(35)  # a head-only glance may roll J4/J6 this much, more looks like a twist
FORWARD = np.array([1.0, 0.0, 0.0])  # the head looks along its own +x
UP = np.array([0.0, 0.0, 1.0])       # world up


def unit(v) -> np.ndarray:
    """same direction, length 1"""
    v = np.array(v, dtype=float)
    return v / np.linalg.norm(v)


def wrap(angle: float) -> float:
    """keep an angle inside -pi..pi"""
    return (angle + np.pi) % (2 * np.pi) - np.pi


def angle_about(axis, a, b) -> float:
    """signed angle to spin vector a onto vector b, turning around axis"""
    k = unit(axis)
    a_flat = a - k * (k @ a)  
    b_flat = b - k * (k @ b)
    angle = np.arctan2(k @ np.cross(a_flat, b_flat), a_flat @ b_flat)
    return angle


def closest_turn(angle: float, current: float, limit: float) -> float:
    """
        angle and angle +-360 point the same way. pick the one inside +-limit that is
        nearest to current: the servo can't spin through 180, so it must go the real way round.
    """
    options = [angle - 2 * np.pi, angle, angle + 2 * np.pi]
    options = [a for a in options if abs(a) <= limit]
    if not options:
        options = [np.clip(angle, -limit, limit)]
    best = min(options, key=lambda a: abs(a - current))
    return best


def j5_options(a4, a5, d) -> list[float]:
    """
        J4 spins around a4, so it can't change how much the head points along a4.
        J5 alone has to get that part right: solve A*cos(t) + B*sin(t) + C = a4 . d
    """
    k = unit(a5)
    A = a4 @ FORWARD - (a4 @ k) * (k @ FORWARD)
    B = a4 @ np.cross(k, FORWARD)
    C = (a4 @ k) * (k @ FORWARD)

    r = np.hypot(A, B)
    phi = np.arctan2(B, A)
    x = np.clip((a4 @ d - C) / r, -1, 1)  # clip = closest we can get if out of reach

    options = [wrap(phi + np.arccos(x)), wrap(phi - np.arccos(x))]
    return options


def wrist_solve(q: list[float], target, limits: list[tuple[float, float]]) -> list[float]:
    """
        keep J1-J3, find J4, J5, J6 so the head points at target (x, y, z metres from the base)
        and stays level. returns a new q.
        limits = robot.limits. J4-J6 turn the same amount both ways, so only the max is used
    """
    j4_max, j5_max, j6_max = (hi for _, hi in limits[3:6])
    q = list(q)
    start = list(q)  # where the wrist is now: choose the answer that moves it the least
    a4 = unit(JOINTS[3][1])
    a5 = unit(JOINTS[4][1])
    a6 = unit(JOINTS[5][1])

    for _ in range(3):  # repeat: the head shifts a bit when the wrist turns, so re-aim
        frames = fk(q)
        R3 = frames[2][1]         # upper arm frame (J4 sits on it)
        head_pos = frames[5][0]

        d = R3.T @ unit(np.array(target) - head_pos)  # target direction, seen from the upper arm

        # 1) J5 tilt options, then the J4 roll that swings the head onto the target
        best = None
        for t5 in j5_options(a4, a5, d):
            v = rot(a5, t5) @ FORWARD            # where the head points after J5 only
            t4 = angle_about(a4, v, d)

            if np.linalg.norm(v - a4 * (a4 @ v)) < 1e-6:  # gimbal lock: any J4 works
                t4 = start[3]
            t4 = closest_turn(t4, start[3], j4_max)

            # cost = how far the wrist really has to move, too much tilt is not allowed
            cost = abs(t4 - start[3]) + abs(t5 - start[4])
            if abs(t5) > j5_max:
                cost += 100
            if best is None or cost < best[0]:
                best = (cost, t4, t5)

        q[3], q[4] = best[1], best[2]

        # 2) J6: roll the head so its up matches world up as closely as possible
        q[5] = 0.0
        R_head = fk(q)[5][1]
        q[5] = closest_turn(angle_about(R_head @ a6, R_head @ UP, UP), start[5], j6_max)

    return q


def aim_error(q: list[float], target) -> float:
    """angle (radians) between where the head looks and the direction to target"""
    pos, R = fk(q)[5]
    error = np.arccos(np.clip(R @ FORWARD @ unit(np.array(target) - pos), -1, 1))
    return error


def glance(q: list[float], target, limits: list[tuple[float, float]]) -> list[float] | None:
    """the pose that looks at target by moving only the head. None if that can't work"""
    if aim_error(q, target) > FOV_HALF:
        return None

    pose = wrist_solve(q, target, limits)
    small_roll = abs(pose[3]) <= MAX_ROLL and abs(pose[5]) <= MAX_ROLL
    on_target = aim_error(pose, target) < np.radians(2)  # J5 limit can make it miss
    return pose if small_roll and on_target else None


def turn(q: list[float], target, limits: list[tuple[float, float]]) -> list[float]:
    """the pose where the body (J1) faces target and the wrist just tilts (J5), no roll"""
    q = list(q)
    q[0] = -np.arctan2(target[1], target[0])  # minus: J1's axis points down
    q[3] = 0.0
    q[5] = 0.0
    body = clamp(q, limits)

    for _ in range(3):  # repeat: the head shifts a bit when it turns, so re-aim
        pos, R = fk(q)[5]
        look, d = R @ FORWARD, unit(np.array(target) - pos)
        q[0] -= wrap(np.arctan2(d[1], d[0]) - np.arctan2(look[1], look[0]))
        q[4] -= np.arcsin(d[2]) - np.arcsin(look[2])  # minus: J5 positive = head down

    q[0] = wrap(q[0])
    q[4] = wrap(q[4])
    q = clamp(q, limits)
    if aim_error(q, target) < np.radians(2):
        return q
    return wrist_solve(body, target, limits)  # that can't reach it (behind, very close), so use the whole wrist


def look_at(robot, target, duration: float = 0.5) -> str:
    """
        point the head at target (x, y, z metres from the base) and wait until it's there.
        a head-only glance if that works, otherwise the body turns.
        returns "glance" or "turn" (handy for debugging).
    """
    q = robot.read_joints()
    pose = glance(q, target, robot.limits)
    how = "glance" if pose else "turn"
    run(move_steps(robot, pose or turn(q, target, robot.limits), duration))
    return how
