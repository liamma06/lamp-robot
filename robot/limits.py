import numpy as np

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
    fold = np.interp(deg, J2_DEG, J3_MIN) + MARGIN

    if fold > np.degrees(lo) + MARGIN:  # only when the table asks for more than the normal limit
        lo = max(lo, np.radians(fold))

    if deg > J2_BACK:
        hi = min(hi, np.radians(J3_MAX_BACK))

    return float(lo), float(hi)
