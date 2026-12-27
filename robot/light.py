"""
The LED ring: a lamp light, with a small sign drawn on top of it.

    light.set(brightness=0.8, warmth=0.9)   # "I want warm lights"
    light.change(brightness=0.2)            # "make it brighter"
    light.sign("listening")

Nothing changes at once: step() fades a little each time, call it 50 times a second.
"""
import numpy as np
from limits import NUM_LEDS
from motion import RATE

# colours are red, green, blue from 0 to 1. full brightness of both stays under MAX_AMPS in limits.py,
# or a moving sign would make the lamp light flicker
COOL = np.array([0.65, 0.65, 0.65])  # warmth 0
WARM = np.array([1.0, 0.55, 0.2])    # warmth 1
BLUE = (0.0, 0.3, 1.0)
FADE = 0.08  # part of the way to go each step: a fade takes about 1 s

# ---- signs: seconds since it started -> {led number: colour}. LED 0 is the top one ----


def dot(t):
    """on, but not listening to you"""
    return {0: BLUE}


def listening(t):
    """the dot grows and breathes"""
    level = 0.75 + 0.25 * np.cos(2 * np.pi * t / 1.5)
    return {led: np.multiply(BLUE, level) for led in range(-3, 4)}


SIGNS = {"dot": dot, "listening": listening}


class Light:
    def __init__(self, robot):
        self.robot = robot
        self.on = False
        self.brightness, self.warmth = 0.6, 0.5  # both 0 to 1
        self.sign("dot")
        self.colors = np.zeros((NUM_LEDS, 3))    # what the ring shows now

    def set(self, brightness: float | None = None, warmth: float | None = None) -> None:
        """leave one out to keep it as it is"""
        if brightness is not None:
            self.brightness = min(1.0, max(0.0, brightness))
        if warmth is not None:
            self.warmth = min(1.0, max(0.0, warmth))

    def change(self, brightness: float = 0.0, warmth: float = 0.0) -> None:
        """a bit more or less than now"""
        self.set(self.brightness + brightness, self.warmth + warmth)

    def sign(self, name: str) -> None:
        """show a sign from SIGNS until the next one"""
        if name not in SIGNS:
            raise ValueError(f"no sign called {name}. pick from: {', '.join(SIGNS)}")
        self.sign_name = name
        self.sign_steps = 0

    def step(self) -> None:
        """fade a little towards what the ring should show"""
        goal = np.zeros((NUM_LEDS, 3))
        if self.on:
            goal[:] = self.brightness * (COOL + (WARM - COOL) * self.warmth)
            for led, color in SIGNS[self.sign_name](self.sign_steps / RATE).items():
                goal[led] = color
        self.sign_steps += 1

        self.colors = self.colors + FADE * (goal - self.colors)
        if np.abs(goal - self.colors).max() < 0.005:  # close enough, or it would never be fully off
            self.colors = goal
        self.robot.write_light(self.colors)
