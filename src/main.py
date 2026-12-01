"""Run a demonstrative target solve and trajectory animation."""
import numpy as np
import matplotlib.pyplot as plt
from .robot_parameters import DEFAULT_ROBOT
from .inverse_kinematics import inverse_kinematics
from .forward_kinematics import forward_kinematics
from .trajectory_planning import cubic_joint_trajectory
from .simulator import plot_robot,animate_joint_trajectory

def main():
    params=DEFAULT_ROBOT
    start=np.deg2rad([0,15,-30])
    target=np.array([0.38,0.12,0.52])
    goal=inverse_kinematics(target,params,branch="elbow_down")
    T,points=forward_kinematics(goal,params)
    print("Target position (m):",target)
    print("Solved joint angles (deg):",np.round(np.rad2deg(goal),3))
    print("FK position (m):",np.round(T[:3,3],5))
    t,q,qd,qdd=cubic_joint_trajectory(start,goal,duration=2.0,dt=0.02)
    plot_robot(goal,params,target=target);plt.show()
    fig,anim=animate_joint_trajectory(q,params);plt.show()
if __name__=="__main__":main()
