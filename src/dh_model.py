"""Reusable homogeneous-transform and link-transform utilities.

This project uses a yaw-base plus two pitch joints. The arm links are modelled
with explicit rigid transforms (Rz for base yaw, Ry for pitch joints and
translations along the link-local x direction). A generic standard-DH helper
is also included for future DH-table studies.
"""
import numpy as np

def dh_transform(theta,d,a,alpha):
    ct,st,ca,sa=np.cos(theta),np.sin(theta),np.cos(alpha),np.sin(alpha)
    return np.array([[ct,-st*ca,st*sa,a*ct],
                    [st,ct*ca,-ct*sa,a*st],
                    [0,sa,ca,d],[0,0,0,1]],float)

def rotation_z(theta):
    c,s=np.cos(theta),np.sin(theta)
    return np.array([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]],float)

def rotation_y(theta):
    c,s=np.cos(theta),np.sin(theta)
    return np.array([[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]],float)

def translation(x=0.0,y=0.0,z=0.0):
    T=np.eye(4);T[:3,3]=[x,y,z];return T

def link_transform(pitch,length):
    """Pitch about local Y followed by translation along local X."""
    return rotation_y(pitch)@translation(length,0,0)

def chain_from_dh(rows):
    """Multiply standard DH rows, each [theta,d,a,alpha]."""
    T=np.eye(4)
    for row in rows:T=T@dh_transform(*row)
    return T
