import numpy as np
from kinematics import fk

MAX_SPEED = 1.5    # rad/s
MAX_DT = 0.1       # s, longest gap between two writes that counts as one motion
MIN_HEIGHT = 0.16  # m, head above the bottom of the base
REST_HEIGHT = 0.14 # m, only for the last move of rest_steps()
MAX_REACH = 0.27   # m, head from the middle of the base (keeps J2 under its 1.47 N*m brief-hold limit)

NUM_LEDS = 24
LED_AMPS = 0.02    # one colour of one LED at full
MAX_AMPS = 1.0     # the whole ring. all white would be 1.44, change this once the power supply is known

# smallest J3 (deg) that doesn't hit anything for each J2 (deg), from the CAD.
# leaning J2 forward pushes the head down into the base, so J3 has to fold up with it.
J2_DEG = [-150, -140, -130, -120, -110, -100, -90, -80, -70, -60, -50, -40, -30, -20, -10,   0,  42]
J3_MIN = [ 122,  104,   86,   66,   46,   24,   4,   2,  -2,  -4,  -8, -14, -20, -24, -28, -30, -30]

MARGIN = 5        # deg, extra room on top of the table
J2_BACK = 30      # deg, leaning back past this...
J3_MAX_BACK = 125  # deg, ...J3 can't fold all the way


def j3_range(j2: float, lo: float, hi: float) -> tuple[float, float]:
    """
        (min, max) J3 angle allowed at this J2 angle, all in radians.
        lo, hi = the normal J3 limits
    """
    deg = np.degrees(j2)
    fold = np.interp(deg, J2_DEG, J3_MIN)

    if fold > np.degrees(lo) + 0.01:  # only when the table asks for more than the normal limit (0.01: rounding)
        lo = max(lo, np.radians(fold + MARGIN))

    if deg > J2_BACK:
        hi = min(hi, np.radians(J3_MAX_BACK))

    return float(lo), float(hi)


def clamp(q: list[float], joint_limits: list[tuple[float, float]]) -> list[float]:
    """force each angle inside its limits. bad values raise instead of moving the lamp"""
    if len(q) != len(joint_limits):
        raise ValueError(f"need {len(joint_limits)} angles, got {len(q)}")
    if not np.all(np.abs(q) <= 2 * np.pi):  # also catches NaN
        raise ValueError(f"bad angles (degrees instead of radians?): {q}")

    q = [max(lo, min(hi, a)) for a, (lo, hi) in zip(q, joint_limits)]
    lo, hi = j3_range(q[1], *joint_limits[2])
    q[2] = max(lo, min(hi, q[2]))
    return q


def safe_light(colors) -> np.ndarray:
    """24 colours (red, green, blue from 0 to 1), dimmed if together they draw too much current"""
    colors = np.array(colors, dtype=float)
    if colors.shape != (NUM_LEDS, 3) or not np.all(np.isfinite(colors)):
        raise ValueError(f"need {NUM_LEDS} colours of 3 numbers")
    colors = np.clip(colors, 0, 1)
    amps = colors.sum() * LED_AMPS
    return colors * min(1, MAX_AMPS / amps) if amps else colors


def head_position(q: list[float]) -> tuple[float, float]:
    """(height, reach) of the head in metres"""
    x, y, z = fk(q)[5][0]
    return z, np.hypot(x, y)


def safe_pose(q: list[float], last_q: list[float], dt: float, joint_limits: list[tuple[float, float]],
              min_height: float = MIN_HEIGHT) -> list[float]:
    """
        the pose that is safe to send, dt seconds after last_q.
        stays at last_q if the head would get too low or too far out.
    """
    q = np.array(clamp(q, joint_limits))
    last = np.array(last_q)

    # too fast: slow every joint by the same amount, so the path keeps its shape
    biggest = np.abs(q - last).max()
    if biggest > MAX_SPEED * dt:
        q = last + (q - last) * MAX_SPEED * dt / biggest

    # outside the safe area, only moves that head back in are allowed
    height, reach = head_position(q)
    last_height, last_reach = head_position(last)
    too_low = height < min_height and height < last_height
    too_far = reach > MAX_REACH and reach > last_reach
    if too_low or too_far:
        return last.tolist()

    return q.tolist()
