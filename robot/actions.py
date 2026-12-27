"""
Everything the lamp can be told to do. Typed words, the AI and saved recipes all use these.
A command is plain data, [name, {settings}], and a list of them runs in order:

    [["light", {"brightness": 0.3, "warmth": 1}], ["look", {"at": "me"}], ["gesture", {"name": "nod"}]]
"""
import inspect

import numpy as np

from look_at import turn
from motion import RATE
from poses import GESTURES, POSTURE

# directions in degrees, seen by someone sitting in front of the lamp. 0, 0 = straight at them
PLACES = {
    "desk": {"left": 0, "up": -30},
    "window": {"left": 70, "up": 10},
}
EYE_HEIGHT = 0.26  # m, the head in POSTURE
MAX_WAIT = 3       # s, for the head to get there before the next command. a moving face never quite stops


def between(name, value, low, high):
    if not isinstance(value, (int, float)) or not low <= value <= high:  # also catches NaN
        raise ValueError(f"{name} must be a number from {low} to {high}, got {value!r}")


def one_of(name, value, options):
    if value not in options:
        raise ValueError(f"no {name} called {value!r}. pick from: {', '.join(options)}")


class Actions:
    """each command checks its settings and returns the function that does it, so nothing moves if one is wrong"""

    def __init__(self, motion, find_me):
        self.motion = motion
        self.find_me = find_me  # returns where you are (x, y, z), or None
        self.looking = None     # the last look command
        self.commands = {"light": self.light, "look": self.look, "gesture": self.gesture,
                         "sleep": self.sleep, "do_nothing": self.do_nothing}

    def light(self, brightness=None, warmth=None):
        """both 0 to 1. leave one out to keep it"""
        for name, value in (("brightness", brightness), ("warmth", warmth)):
            if value is not None:
                between(name, value, 0, 1)
        return lambda: self.motion.light.set(brightness, warmth)

    def look(self, at=None, left=None, up=None):
        """at "me", at a place, or in a direction (degrees, minus = right or down)"""
        if at is not None:
            one_of("place", at, ["me", *PLACES])
            if left is not None or up is not None:
                raise ValueError("use a place or a direction, not both")
            looking = {"at": at}
        elif left is None and up is None:
            raise ValueError("look where?")
        else:
            looking = {"left": left or 0, "up": up or 0}

        if at != "me":
            direction = PLACES.get(at, looking)
            between("left", direction["left"], -140, 140)
            between("up", direction["up"], -60, 60)

        def act():
            self.looking = looking
            if at == "me":
                self.motion.follow(self.find_me)
            else:
                self.motion.hold(self._pose(**direction))
        return act

    def gesture(self, name):
        one_of("gesture", name, GESTURES)
        return lambda: self.motion.play(name)

    def sleep(self):
        return self.motion.sleep

    def do_nothing(self):
        """they weren't talking to the lamp"""
        return lambda: None

    def state(self) -> dict:
        """what the lamp is doing now, so "a bit less" makes sense"""
        light = self.motion.light
        return {"doing": self.motion.doing, "looking": self.looking,
                "brightness": round(light.brightness, 2), "warmth": round(light.warmth, 2)}

    def start(self, commands):
        """check every command, then return the steps that do them in order. call next() on it once per tick"""
        return self._steps([self._check(*command) for command in commands])

    def _check(self, name, settings):
        one_of("command", name, self.commands)
        try:
            inspect.signature(self.commands[name]).bind(**settings)
        except TypeError as e:
            raise ValueError(f"{name}: {e}") from None
        return self.commands[name](**settings)

    def _steps(self, acts):
        for act in acts:
            act()
            waited = 0
            while self.motion.busy or (not self.motion.arrived and waited < MAX_WAIT * RATE):
                waited += not self.motion.busy
                yield

    def _pose(self, left, up):
        """the pose that looks in a direction, always the same one for the same direction"""
        a, b = np.radians([-left, up])  # their left is the lamp's right
        point = [np.cos(b) * np.cos(a), np.cos(b) * np.sin(a), EYE_HEIGHT + np.sin(b)]  # 1 m away
        return turn(POSTURE, point, self.motion.robot.limits)
