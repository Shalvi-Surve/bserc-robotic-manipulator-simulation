# RoboLab — 3-DOF Robotic Manipulator Simulation

<p align="center">
  <strong>Design, Kinematics, Workspace Exploration & Pick-and-Place Trajectory Simulation</strong>
</p>

<p align="center">
  A Python-based robotics simulation platform for exploring manipulator positioning, analytical inverse kinematics, trajectory planning and reachable workspace visualization through an interactive Streamlit dashboard.
</p>

---

## Overview

**RoboLab** is a computational simulation project focused on the design, modelling and motion analysis of a three-degree-of-freedom robotic manipulator for pick-and-place positioning tasks.

The system models a yaw-controlled base coupled with a two-link pitch mechanism, enabling end-effector positioning in three-dimensional Cartesian space. It integrates geometric forward kinematics, analytical inverse kinematics, trajectory generation and workspace sampling into a modular Python implementation.

An interactive Streamlit dashboard provides a visual environment for exploring robot configurations, solving Cartesian positioning problems, generating motion trajectories and examining the manipulator's sampled workspace.

The project is designed as an educational and engineering simulation framework for understanding fundamental robotic manipulator behaviour before physical implementation.

---

## Project Objectives

- Develop a modular three-degree-of-freedom robotic manipulator model.
- Implement forward kinematics for Cartesian position computation.
- Develop analytical inverse kinematics with multiple elbow configurations.
- Investigate target reachability and joint configurations.
- Generate joint-space trajectories using smooth interpolation.
- Generate Cartesian waypoint trajectories through inverse kinematics.
- Analyze joint position, velocity and acceleration profiles.
- Explore the reachable workspace through joint-space sampling.
- Develop an interactive visualization and analysis dashboard using Streamlit.

---

## Robot Configuration

The simulated manipulator consists of three revolute joints:

| Joint | Description | Function |
|---|---|---|
| q1 | Base yaw | Rotates the manipulator about the vertical axis |
| q2 | Shoulder pitch | Controls the upper-link inclination |
| q3 | Elbow pitch | Controls the relative inclination of the lower link |

### Robot Parameters

| Parameter | Value |
|---|---:|
| Degrees of freedom | 3 |
| Base height | 0.40 m |
| Upper link length | 0.35 m |
| Lower link length | 0.30 m |
| Joint 1 | Base yaw |
| Joint 2 | Shoulder pitch |
| Joint 3 | Elbow pitch |

---

## System Architecture

```mermaid
flowchart TD
    A[User Inputs / Cartesian Target] --> B[Robot Parameter Configuration]
    B --> C[Inverse Kinematics Solver]
    C --> D[Joint Configuration]
    D --> E[Forward Kinematics Verification]
    E --> F[Trajectory Planning]
    F --> G[Trajectory Sampling]
    G --> H[Position, Velocity and Acceleration Analysis]
    H --> I[Interactive Visualization]
    B --> J[Workspace Sampling]
    J --> I
```

---

## Features

### 1. Forward Kinematics

Forward kinematics calculates the Cartesian position of the manipulator's end-effector from the joint configuration.

The geometric model computes the end-effector position using the robot's base rotation and two-link pitch configuration.

The calculated position enables visualization and numerical consistency checks against inverse kinematics solutions.

### 2. Analytical Inverse Kinematics

The inverse kinematics module determines the joint angles required to reach a specified Cartesian target.

Implemented capabilities include:

- Cartesian target positioning.
- Analytical geometric solution.
- Base yaw calculation.
- Two-link planar inverse kinematics.
- Elbow configuration branches.
- Target reachability handling.
- Optional joint-limit checks.

### 3. Joint-Space Trajectory Planning

The trajectory planning module generates smooth joint-space motion between configurations.

The implementation includes interpolation methods for generating intermediate joint positions and time-dependent motion profiles.

Trajectory analysis includes:

- Joint angle versus time.
- Joint velocity versus time.
- Joint acceleration versus time.

### 4. Cartesian Trajectory Generation

Cartesian trajectory generation enables the manipulator to move between spatial waypoints.

The Cartesian waypoint sequence is mapped into joint configurations through inverse kinematics, allowing the resulting motion to be analyzed in joint space.

### 5. Workspace Exploration

The workspace analysis module samples joint configurations and computes corresponding end-effector positions using forward kinematics.

The sampled positions are visualized to explore the spatial reach of the manipulator.

Workspace analysis includes:

- Joint-space sampling.
- Cartesian coordinate computation.
- Three-dimensional workspace visualization.
- Spatial projection analysis.

The workspace visualization is based on sampled configurations and should not be interpreted as a complete analytical workspace boundary.

### 6. Interactive Streamlit Dashboard

RoboLab includes an interactive dashboard designed to provide an accessible interface for exploring the simulation.

| Dashboard Module | Functionality |
|---|---|
| Overview | Project introduction, architecture and default demonstration |
| Interactive Kinematics | Cartesian target inputs, IK branch selection and positioning results |
| Trajectory Lab | Start and goal coordinates, motion parameters and trajectory plots |
| Workspace Analysis | Joint-space sampling and workspace visualization |
| Methodology | Robot model, mathematical methodology and parameters |
| Limitations | Engineering scope, assumptions and current limitations |

---

## Mathematical Model

The manipulator's geometric model uses three joint variables:

- \(q_1\): base yaw.
- \(q_2\): shoulder pitch.
- \(q_3\): elbow pitch.

For the pitch-positive-up convention, the radial and vertical position equations are expressed as:

\[
r=L_1\cos(q_2)+L_2\cos(q_2+q_3)
\]

\[
z=h+L_1\sin(q_2)+L_2\sin(q_2+q_3)
\]

The Cartesian coordinates are:

\[
x=r\cos(q_1)
\]

\[
y=r\sin(q_1)
\]

where:

- \(h\) is the base height.
- \(L_1\) is the upper-link length.
- \(L_2\) is the lower-link length.
- \(r\) is the radial distance from the vertical base axis.

These equations describe the geometric position model. The implemented transformation utilities and coordinate conventions should be interpreted according to the actual source-code implementation.

---

## Trajectory Planning

The trajectory planning framework supports joint-space interpolation and Cartesian waypoint-based motion.

For cubic smoothstep interpolation, the normalized trajectory parameter can be expressed as:

\[
s(u)=3u^2-2u^3
\]

where \(u\) is the normalized time parameter.

This interpolation produces a smooth position progression with zero velocity at the endpoints.

The generated trajectory is evaluated through joint position, velocity and acceleration plots to study motion behaviour over time.

---

## Technology Stack

| Component | Technology |
|---|---|
| Programming Language | Python |
| Numerical Computation | NumPy |
| Scientific Computation | SciPy |
| Interactive Dashboard | Streamlit |
| Visualization | Plotly / Matplotlib |
| Testing | Pytest |

*Technology listings should be verified against the project's actual requirements and source code.*

---

## Project Structure

```text
bserc-robotic-manipulator-simulation/
│
├── app.py
├── README.md
├── PROJECT_PROPOSAL.md
├── project_str.txt
├── requirements.txt
│
├── src/
│   ├── robot_parameters.py
│   ├── dh_model.py
│   ├── forward_kinematics.py
│   ├── inverse_kinematics.py
│   ├── trajectory_planning.py
│   ├── simulator.py
│   └── main.py
│
├── tests/
│   └── test_kinematics.py
│
├── docs/
│   ├── presentation/
│   ├── references/
│   └── technical_report/
│
├── media/
│
└── results/
    ├── plots/
    ├── simulation/
    └── workspace/
```

*The directory tree reflects the intended project organization; adjust it to match the repository's actual contents.*

---

## Installation and Execution

### Prerequisites

- Python 3.10 or later, subject to dependency compatibility.
- Git.
- pip.

### Clone the Repository

```bash
git clone https://github.com/Shalvi-Surve/bserc-robotic-manipulator-simulation.git
cd bserc-robotic-manipulator-simulation
```

### Create a Virtual Environment

**Windows:**

```powershell
python -m venv venv
venv\Scripts\activate
```

**Linux / macOS:**

```bash
python3 -m venv venv
source venv/bin/activate
```

### Install Dependencies

```bash
python -m pip install -r requirements.txt
```

### Launch the Streamlit Dashboard

```bash
streamlit run app.py
```

The dashboard should open in your browser, typically at:

```text
http://localhost:8501
```

### Run the Core Demonstration

```bash
python -m src.main
```

### Run Tests

```bash
pytest -q
```

---

## Simulation Outputs

The project provides computational and visualization outputs for exploring the robotic manipulator.

| Output | Description |
|---|---|
| End-effector coordinates | Cartesian positioning results from forward kinematics |
| IK solutions | Joint configurations for selected Cartesian targets |
| IK branch solutions | Alternative elbow configurations where supported |
| Joint trajectory | Joint angle profiles over time |
| Joint velocity | Time-dependent joint velocity profiles |
| Joint acceleration | Time-dependent joint acceleration profiles |
| Cartesian trajectory | Spatial path between selected waypoints |
| Workspace samples | End-effector positions generated from sampled joint configurations |

---

## Testing and Verification

The project includes software-level tests for selected kinematics and trajectory functions.

Depending on the implemented test suite, verification covers:

- Forward and inverse kinematics consistency.
- Position output structure.
- Unreachable-target handling.
- IK branch solution consistency.
- Trajectory endpoint behaviour.
- Smooth trajectory properties.
- Cartesian trajectory generation.

Software tests establish consistency for the tested cases. They do not establish physical robot accuracy, hardware performance or exhaustive mathematical validation.

---

## Current Limitations

RoboLab is currently a computational position-kinematics simulation.

The current scope does not establish:

- Physical robot hardware implementation.
- Real-world positioning accuracy.
- Actuator torque modelling.
- Full rigid-body dynamics.
- Collision detection.
- Obstacle avoidance.
- Grasping or object manipulation hardware.
- Real-time sensor feedback.
- Physical experimental validation.
- Complete end-effector orientation control.

The workspace is explored through computational sampling rather than a complete analytical workspace-boundary derivation.

The kinematic transformation conventions and implementation consistency require engineering verification before the model is used for physical deployment.

---

## Future Scope

Potential extensions include:

- Formal transformation-chain reconciliation and validation.
- Jacobian-based kinematic analysis.
- Singularities and manipulability analysis.
- Collision detection and obstacle avoidance.
- Dynamic modelling.
- Actuator and torque modelling.
- Advanced trajectory optimization.
- Time-optimal motion planning.
- Spline-based motion planning.
- ROS 2 integration.
- Gazebo or physics-based simulation.
- Digital twin development.
- Gripper modelling.
- Vision-based target detection.
- Physical manipulator integration.
- Sensor feedback and closed-loop control.

---

## Project Context

Developed as part of the **BSERC Def-Space Autumn Internship**, with a focus on computational robotics, manipulator modelling, kinematics, trajectory planning and interactive engineering simulation.

---

## Author

**Shalvi Atul Surve**

AI/ML | Robotics | Aerospace & Engineering Simulation

---

## License

Add a license to the repository if you intend to permit public reuse, modification or redistribution. Until a license is added, the repository remains subject to default copyright restrictions.

---

<p align="center">
  <strong>RoboLab — Exploring Robotic Kinematics Through Interactive Simulation</strong>
</p>
