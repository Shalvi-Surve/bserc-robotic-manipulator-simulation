"""Analytical position IK for the yaw-base, two-link pitch arm."""
import numpy as np
from .robot_parameters import DEFAULT_ROBOT
from .forward_kinematics import end_effector_position

def inverse_kinematics(target,params=DEFAULT_ROBOT,branch="elbow_down",check_limits=False):
    """Solve target [x,y,z] for q=[base yaw, shoulder pitch, elbow pitch].

    Returns radians. branch may be elbow_down or elbow_up.
    """
    x,y,z=np.asarray(target,float);q1=np.arctan2(y,x);r=np.hypot(x,y);dz=z-params.base_height
    L1,L2=params.link_1,params.link_2
    c3=(r*r+dz*dz-L1*L1-L2*L2)/(2*L1*L2)
    if c3<-1-1e-9 or c3>1+1e-9:raise ValueError("Target is outside the reachable workspace.")
    c3=float(np.clip(c3,-1,1));s3=np.sqrt(max(0,1-c3*c3))
    if branch=="elbow_down":q3=np.arctan2(-s3,c3)
    elif branch=="elbow_up":q3=np.arctan2(s3,c3)
    else:raise ValueError("branch must be 'elbow_down' or 'elbow_up'")
    q2=np.arctan2(dz,r)-np.arctan2(L2*np.sin(q3),L1+L2*np.cos(q3))
    q=np.array([q1,q2,q3])
    if check_limits:
        for angle,(lo,hi) in zip(q,params.joint_limits_rad):
            if not lo<=angle<=hi:raise ValueError("IK solution violates joint limits.")
    return q

def solve_ik_candidates(target,params=DEFAULT_ROBOT,check_limits=False):
    return [inverse_kinematics(target,params,b,check_limits) for b in ("elbow_down","elbow_up")]
