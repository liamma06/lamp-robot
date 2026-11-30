from base import Robot
import pybullet as p
from pathlib import Path

class SimRobot(Robot):

    def __init__(self):
        """
            Opens Pybullet, load lamp.urdf and read joint limits directly from it 
        """

        p.connect(p.GUI)

        urdf_path = str(Path(__file__).parent.parent/"sim"/"lamp.urdf")
        self.lamp_id = p.loadURDF(urdf_path, useFixedBase = True)

        self.joints = []
        limits = []

        #read limits from each joint
        for j in range(p.getNumJoints(self.lamp_id)):
            info = p.getJointInfo(self.lamp_id,j)

            if info[2] == p.JOINT_REVOLUTE:
                self.joints.append(j)
                limits.append([info[8],info[9]])

        super().__init__(limits) #setup robot too. 