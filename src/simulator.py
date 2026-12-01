"""Matplotlib visualization and animation of manipulator configurations."""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from .forward_kinematics import forward_kinematics

def plot_robot(joints,params,target=None,ax=None):
    _,p=forward_kinematics(joints,params)
    if ax is None:fig=plt.figure(figsize=(8,7));ax=fig.add_subplot(111,projection="3d")
    else:fig=ax.figure
    ax.plot(p[:,0],p[:,1],p[:,2],marker="o",linewidth=4)
    ax.scatter(*p[-1],s=65,label="End effector")
    if target is not None:ax.scatter(*np.asarray(target),marker="x",s=90,label="Target")
    reach=params.base_height+params.maximum_reach
    ax.set_xlim(-reach,reach);ax.set_ylim(-reach,reach);ax.set_zlim(0,reach)
    ax.set_xlabel("X (m)");ax.set_ylabel("Y (m)");ax.set_zlabel("Z (m)")
    ax.set_title(params.name);ax.set_box_aspect((1,1,1));ax.legend()
    return fig,ax

def animate_joint_trajectory(q,params,interval=40):
    q=np.asarray(q);fig=plt.figure(figsize=(8,7));ax=fig.add_subplot(111,projection="3d")
    reach=params.base_height+params.maximum_reach
    ax.set_xlim(-reach,reach);ax.set_ylim(-reach,reach);ax.set_zlim(0,reach)
    ax.set_xlabel("X (m)");ax.set_ylabel("Y (m)");ax.set_zlabel("Z (m)")
    ax.set_title("Joint-Space Trajectory");ax.set_box_aspect((1,1,1))
    line,=ax.plot([],[],[],marker="o",linewidth=4)
    def update(i):
        _,p=forward_kinematics(q[i],params);line.set_data(p[:,0],p[:,1]);line.set_3d_properties(p[:,2]);return (line,)
    animation=FuncAnimation(fig,update,frames=len(q),interval=interval,blit=False)
    return fig,animation

def plot_workspace(points,params):
    points=np.asarray(points)
    fig=plt.figure(figsize=(8,7));ax=fig.add_subplot(111,projection="3d")
    ax.scatter(points[:,0],points[:,1],points[:,2],s=2,alpha=.3)
    reach=params.base_height+params.maximum_reach
    ax.set_xlim(-reach,reach);ax.set_ylim(-reach,reach);ax.set_zlim(0,reach)
    ax.set_xlabel("X (m)");ax.set_ylabel("Y (m)");ax.set_zlabel("Z (m)")
    ax.set_title("Reachable Workspace Sampling");ax.set_box_aspect((1,1,1))
    return fig,ax
