"""A made-up room for the sim and the tests. On the real lamp, the camera or the user's saved spots replace this."""
import time

import numpy as np


def pretend_room(now=time.monotonic) -> dict:
    """name -> function that returns where it is now: (x, y, z) in metres from the middle of the base"""
    return {
        "me": lambda: (0.55, 0.08 * np.sin(now()), 0.42),  # sitting in front of the lamp, swaying a bit
        "desk": lambda: (0.45, 0.0, 0.0),
        "window": lambda: (0.5, -1.4, 0.5),
    }
