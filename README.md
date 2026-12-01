# 3-DOF Robotic Manipulator Simulation

A modular simulation of a yaw-base, two-link RRR manipulator. The initial implementation includes position forward kinematics, analytical inverse kinematics with elbow branches, joint-space and Cartesian-line trajectory generation, workspace visualization helpers and animation.

## Run
```powershell
python -m pip install -r requirements.txt
python -m src.main
pytest -q
```
The model is an educational position-kinematics simulation. It does not yet include robot dynamics, actuator torque models, grasping, collision avoidance or hardware validation.
