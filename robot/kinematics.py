import numpy as np

# (origin, axis) for J1..J6, copied from sim/lamp.urdf (metres)
# origin: offset from the parent joint, parent frame
# axis:   direction the joint spins around, in its own frame
JOINTS = [
    ([-0.000005000,  0.000000000,  0.060450000], [ 0.000000000,  0.000000000, -1.000000000]),  # J1
    ([-0.000037403,  0.000000000,  0.040110000], [ 0.008726535, -0.999961923,  0.000000000]),  # J2
    ([-0.131207653,  0.000000000,  0.075750000], [ 0.008726535, -0.999961923,  0.000000000]),  # J3
    ([ 0.099689556,  0.001859000,  0.044903500], [-0.984770255, -0.008593960, -0.173648178]),  # J4
    ([ 0.042792520, -0.001859000,  0.007547500], [-0.008726535,  0.999961923,  0.000000000]),  # J5
    ([ 0.050758980,  0.001947000,  0.007412000], [-0.999961923, -0.008726535,  0.000000000]),  # J6
]

def rot(axis: list[float], angle: float) -> np.ndarray:
    """
        3x3 rotation matix for spinning angle about axis
        rodrigues rotation formula
    """

    k = np.array(axis) / np.linalg.norm(axis)
    x, y, z = k

    K = np.array([
        [ 0, -z,  y],
        [ z,  0, -x],
        [-y,  x,  0],
    ])

    Rot = np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)
    return Rot


def fk(q: list[float]) -> list[tuple[np.ndarray, np.ndarray]]:
    """
        forward kinematics: 6 joint angles -> (p, R) of every link frame, J1 -> J6
        p = position in metres, R = 3x3 rotation (columns = the frame's x, y, z axes)
    """
    p = np.zeros(3)   # start at the base
    R = np.eye(3)     # facing the world axes
    frames = []

    for (origin, axis), angle in zip(JOINTS, q):
        p = p + R @ origin             # walk the bone to this joint
        R = R @ rot(axis, angle)       # turn by this joint
        frames.append((p, R))

    return frames

