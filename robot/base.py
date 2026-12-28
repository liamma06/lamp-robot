import time
from abc import ABC, abstractmethod
from limits import MAX_DT, MIN_HEIGHT, clamp, safe_light, safe_pose

class Robot(ABC):
    def __init__(self, limits: list[tuple[float,float]]):
        """
            limits: 6 j1 -> j6 (min,max) pairs in radians 
        """
        self.limits = limits 
        self.last_q = None    # last pose sent
        self.last_time = 0.0

    @abstractmethod
    def _send(self, q: list[float]) -> None:
        """
            receives 6 clamped angles in radians and adjust joint servos
        """
        pass

    @abstractmethod
    def read_joints(self) -> list[float]:
        """
            returns 6 angles in radian j1->j6
        """
        pass

    @abstractmethod
    def set_torque(self, on: bool) -> None:
        """
            servos hold their position (on) or go limp (off)
        """
        pass

    @abstractmethod
    def _send_light(self, colors) -> None:
        """
            receives 24 safe colours (red, green, blue from 0 to 1) for the LED ring
        """
        pass

    def write_light(self, colors) -> None:
        """
            every light change goes through here, so the current is always capped
        """
        self._send_light(safe_light(colors))

    def clamp(self, q: list[float]) -> list[float]:
        """
            force each angle inside its limits 
        """
        return clamp(q, self.limits)

    def write_joints(self, q: list[float], min_height: float = MIN_HEIGHT) -> None:
        """
            every move goes through here, so every move is checked by safe_pose.
            one call only moves a small step: use move_steps to go to a pose
        """
        now = time.monotonic()
        dt = now - self.last_time

        if self.last_q is None or dt > MAX_DT:  # first write or after a pause: check where the lamp really is
            self.last_q = self.read_joints()
            dt = min(dt, MAX_DT)

        self.last_q = safe_pose(q, self.last_q, dt, self.limits, min_height)
        self.last_time = now
        self._send(self.last_q)
