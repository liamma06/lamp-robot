from abc import ABC, abstractmethod
from limits import j3_range

class Robot(ABC):
    def __init__(self, limits: list[tuple[float,float]]):
        """
            limits: 6 j1 -> j6 (min,max) pairs in radians 
        """
        self.limits = limits 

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

    def clamp(self, q: list[float]) -> list[float]:
        """
            force each angle inside its limits 
        """
        if len(q) != len(self.limits):
            raise ValueError(f"Need 6 inputs")

        result = []

        for in_q , limit in zip(q, self.limits):
            hi = limit[1]
            lo = limit[0]

            result.append(max(lo, min(hi, in_q)))

        # J3 has to fold when J2 leans forward, or the head hits the base
        lo, hi = j3_range(result[1], *self.limits[2])
        result[2] = max(lo, min(hi, result[2]))

        # TODO: reach cap (stop the arm stretching out flat), numbers in docs/robot-limits.md

        return result


    def write_joints(self, q: list[float]) -> None:
        """
            script to call clamps before send 
        """
        if len(q) != len(self.limits):
            raise ValueError(f"Need 6 inputs")

        clamped_q = self.clamp(q)
        self._send(clamped_q)

