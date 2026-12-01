"""Robot dimensions and limits for the 3-DOF yaw-base RRR arm."""
from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class RobotParameters:
    base_height: float = 0.40
    link_1: float = 0.35
    link_2: float = 0.30
    joint_limits_deg: tuple = ((-180.0, 180.0), (-90.0, 90.0), (-135.0, 135.0))
    name: str = "3-DOF RRR Manipulator"

    @property
    def joint_limits_rad(self):
        return tuple((np.deg2rad(lo), np.deg2rad(hi)) for lo,hi in self.joint_limits_deg)

    @property
    def maximum_reach(self):
        return self.link_1+self.link_2

DEFAULT_ROBOT=RobotParameters()
