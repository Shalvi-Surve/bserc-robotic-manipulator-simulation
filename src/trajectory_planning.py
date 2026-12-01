"""Joint-space and Cartesian waypoint trajectory utilities."""
import numpy as np
from .inverse_kinematics import inverse_kinematics

def cubic_joint_trajectory(start,goal,duration=2.0,dt=0.02):
    """Cubic smoothstep joint trajectory with zero endpoint velocities."""
    if duration<=0 or dt<=0:raise ValueError("duration and dt must be positive.")
    start,goal=np.asarray(start,float),np.asarray(goal,float)
    n=max(2,int(np.ceil(duration/dt))+1);t=np.linspace(0,duration,n);s=t/duration
    blend=3*s*s-2*s*s*s;blend_dot=(6*s-6*s*s)/duration
    q=start+(goal-start)*blend[:,None];qd=(goal-start)*blend_dot[:,None]
    qdd=(goal-start)*(6-12*s)[:,None]/duration**2
    return t,q,qd,qdd

def linear_joint_trajectory(start,goal,duration=2.0,dt=0.02):
    if duration<=0 or dt<=0:raise ValueError("duration and dt must be positive.")
    start,goal=np.asarray(start,float),np.asarray(goal,float)
    n=max(2,int(np.ceil(duration/dt))+1);t=np.linspace(0,duration,n)
    q=start+(goal-start)*(t/duration)[:,None]
    qd=np.tile((goal-start)/duration,(n,1));qdd=np.zeros_like(q)
    return t,q,qd,qdd

def cartesian_line_trajectory(start_xyz,goal_xyz,params,duration=2.0,dt=0.02,branch="elbow_down"):
    """Linearly interpolate Cartesian position and solve IK at each waypoint."""
    start_xyz,goal_xyz=np.asarray(start_xyz,float),np.asarray(goal_xyz,float)
    n=max(2,int(np.ceil(duration/dt))+1);t=np.linspace(0,duration,n)
    xyz=start_xyz+(goal_xyz-start_xyz)*(t/duration)[:,None]
    q=[]
    for p in xyz:q.append(inverse_kinematics(p,params,branch=branch))
    q=np.asarray(q);qd=np.gradient(q,t,axis=0);qdd=np.gradient(qd,t,axis=0)
    return t,xyz,q,qd,qdd
