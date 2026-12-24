import numpy as np
from kinematics import JOINTS, fk, rot
from motion import move_to

J5_LIMIT = 1.22173     # rad (70 deg), the wrist can only tilt this far
ROLL_LIMIT = 2.96706   # rad (170 deg), J4 can't spin past this (so never through 180)
J6_LIMIT = 1.04720     # rad (60 deg), past this the yoke rubs the camera cable
FOV_HALF = np.radians(30)  # camera half field of view: a target inside is already "seen"
MAX_ROLL = np.radians(35)  # a head-only glance may roll J4/J6 this much, more looks like a twist
POSTURE = list(np.radians([0, -20, 15, 0, 0, 0]))  # default arm pose (option C in test_videos/posture_options.png)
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


def wrist_solve(q: list[float], target) -> list[float]:
    """
        keep J1-J3, find J4, J5, J6 so the head points at target (x, y, z metres from the base)
        and stays level. returns a new q.
    """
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
            t4 = closest_turn(t4, start[3], ROLL_LIMIT)

            # cost = how far the wrist really has to move, too much tilt is not allowed
            cost = abs(t4 - start[3]) + abs(t5 - start[4])
            if abs(t5) > J5_LIMIT:
                cost += 100
            if best is None or cost < best[0]:
                best = (cost, t4, t5)

        q[3], q[4] = best[1], best[2]

        # 2) J6: roll the head so its up matches world up as closely as possible
        q[5] = 0.0
        R_head = fk(q)[5][1]
        q[5] = closest_turn(angle_about(R_head @ a6, R_head @ UP, UP), start[5], J6_LIMIT)

    return q


def aim_error(q: list[float], target) -> float:
    """angle (radians) between where the head looks and the direction to target"""
    pos, R = fk(q)[5]
    error = np.arccos(np.clip(R @ FORWARD @ unit(np.array(target) - pos), -1, 1))
    return error


def look_at(robot, target, duration: float = 0.5) -> str:
    """
        point the head at target (x, y, z metres from the base).
        target already in view and the wrist can reach it with a small roll: head-only glance.
        otherwise: the body (J1) turns to face it and the wrist just tilts.
        returns "glance" or "turn" (handy for debugging).
    """
    q = robot.read_joints()

    # 1) in view? try moving only the head
    if aim_error(q, target) <= FOV_HALF:
        glance = wrist_solve(q, target)
        small_roll = abs(glance[3]) <= MAX_ROLL and abs(glance[5]) <= MAX_ROLL
        on_target = aim_error(glance, target) < np.radians(2)  # J5 limit can make it miss
        if small_roll and on_target:
            move_to(robot, glance, duration)
            return "glance"

    # 2) out of view (or the head would twist): body faces the target, wrist back to no roll
    q[0] = -np.arctan2(target[1], target[0])  # minus: J1's axis points down
    q[3] = 0.0
    q[5] = 0.0
    q = robot.clamp(q)                   # J1 limits before solving the wrist
    q = wrist_solve(q, target)
    move_to(robot, q, duration)
    return "turn"
