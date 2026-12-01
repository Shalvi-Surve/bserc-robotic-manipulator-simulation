import numpy as np
import pytest
from src.robot_parameters import DEFAULT_ROBOT
from src.forward_kinematics import forward_kinematics,end_effector_position
from src.inverse_kinematics import inverse_kinematics,solve_ik_candidates
from src.trajectory_planning import cubic_joint_trajectory,cartesian_line_trajectory

@pytest.mark.parametrize("q",[
    np.deg2rad([20,30,-50]),np.deg2rad([-70,10,45]),np.deg2rad([90,-20,30])
])
def test_fk_ik_position_roundtrip(q):
    p=end_effector_position(q);sol=inverse_kinematics(p,branch="elbow_down")
    assert np.allclose(p,end_effector_position(sol),atol=1e-8)

def test_fk_shapes():
    T,p=forward_kinematics([0.2,0.3,-0.4])
    assert T.shape==(4,4);assert p.shape==(4,3);assert np.allclose(T[:3,3],p[-1])

def test_unreachable_target():
    with pytest.raises(ValueError):inverse_kinematics([5,5,5])

def test_branches_return_same_position():
    p=np.array([.3,.1,.5])
    sols=solve_ik_candidates(p)
    assert all(np.allclose(end_effector_position(s),p) for s in sols)

def test_cubic_endpoint_and_velocity():
    t,q,qd,qdd=cubic_joint_trajectory([0,0,0],[1,-1,.5],2,.02)
    assert np.allclose(q[0],[0,0,0]);assert np.allclose(q[-1],[1,-1,.5])
    assert np.allclose(qd[[0,-1]],0)

def test_cartesian_line_shapes():
    p0=np.array([.30,0,.45]);p1=np.array([.35,.05,.50])
    t,xyz,q,qd,qdd=cartesian_line_trajectory(p0,p1,DEFAULT_ROBOT,1,.1)
    assert xyz.shape[0]==q.shape[0]==len(t)
    assert np.allclose(xyz[0],p0);assert np.allclose(xyz[-1],p1)
