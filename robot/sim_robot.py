from base import Robot
from poses import RESTING
import pybullet as p
from pathlib import Path

URDF = Path(__file__).parent.parent/"sim"/"lamp.urdf"

class SimRobot(Robot):

    def __init__(self, urdf: Path = URDF):
        """
            Opens Pybullet, load the urdf and read joint limits directly from it 
        """

        p.connect(p.GUI)

        self.lamp_id = p.loadURDF(str(urdf), useFixedBase = True)

        self.joints = []
        limits = []

        #read limits from each joint
        for j in range(p.getNumJoints(self.lamp_id)):
            info = p.getJointInfo(self.lamp_id,j)

            if info[2] == p.JOINT_REVOLUTE:
                self.joints.append(j)
                limits.append((info[8],info[9]))

        self.light = None #colours of the LED ring, None = never used
        super().__init__(limits) #setup robot too. 
        self.set_torque(False) #starts asleep

    def _send(self,q: list[float]) -> None:
        for joint_idx, angle in zip(self.joints, q):
            p.resetJointState(self.lamp_id, joint_idx, angle)

    def _send_light(self, colors) -> None:
        self.light = colors #sim/record.py draws it

    def set_torque(self, on: bool) -> None:
        if not on:
            self._send(RESTING) #no physics here, so just put it at RESTING

    def read_joints(self) -> list[float]:
        curr_rad = [] 

        for j in self.joints:
            joint_rad = p.getJointState(self.lamp_id, j)[0]
            curr_rad.append(joint_rad)

        return curr_rad