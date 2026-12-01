"""Forward kinematics for yaw + two pitch joints."""
import numpy as np
from .robot_parameters import DEFAULT_ROBOT
from .dh_model import rotation_z,rotation_y,translation

def forward_kinematics(joints,params=DEFAULT_ROBOT):
    """Return base-to-tip transform and points [base, shoulder, elbow, tip].

    q=(q1,q2,q3) radians. q1 is base yaw; q2 and q3 are pitches
    measured in the arm's radial vertical plane from the horizontal.
    """
    q1,q2,q3=np.asarray(joints,float);L1,L2,h=params.link_1,params.link_2,params.base_height
    T0=translation(0,0,h)@rotation_z(q1)
    T1=T0@rotation_y(-q2)@translation(L1,0,0)
    T2=T1@rotation_y(-q3)@translation(L2,0,0)
    # This transform chain uses pitch-positive-up convention; points are
    # also computed from closed-form expressions to avoid ambiguity.
    r1=L1*np.cos(q2);z1=h+L1*np.sin(q2)
    r2=r1+L2*np.cos(q2+q3);z2=z1+L2*np.sin(q2+q3)
    points=np.array([[0,0,0],[0,0,h],[r1*np.cos(q1),r1*np.sin(q1),z1],
                     [r2*np.cos(q1),r2*np.sin(q1),z2]],float)
    T=np.eye(4);T[:3,3]=points[-1]
    return T,points

def end_effector_position(joints,params=DEFAULT_ROBOT):
    return forward_kinematics(joints,params)[0][:3,3]
