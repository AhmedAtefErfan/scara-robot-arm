# SCARA Robot Arm — Model-Based Design & ROS 2

![MATLAB](https://img.shields.io/badge/MATLAB-R2025b-orange)
![Simulink](https://img.shields.io/badge/Simulink-PID%20Control-blue)
![Simscape](https://img.shields.io/badge/Simscape-Multibody-green)
![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-purple)
![Gazebo](https://img.shields.io/badge/Gazebo-Simulation-red)
![SolidWorks](https://img.shields.io/badge/SolidWorks-CAD-lightgrey)

A 4-DoF SCARA robot taken through a complete **Model-Based Design (MBD)** workflow — from CAD design to control to robotics simulation — where it writes **"AHMED"** and draws a **star** using inverse kinematics.

🎬 **[Watch the demo video](video/scara_montage_v4.mp4)** · 📄 **[Read the full report](report/Report_with_ROS.pdf)**

| Writing "AHMED" | The Robot | Drawing a Star |
|---|---|---|
| ![AHMED complete](images/ahmed_complete.png) | ![SCARA robot](images/robot_front.png) | ![Star drawing](images/star.png) |

## Overview

This project proves a robot in simulation before building hardware:

**SolidWorks → Simscape Multibody → Simulink PID → MATLAB GUI → ROS 2 + Gazebo**

1. **SolidWorks** — mechanical design of the 4-DoF SCARA arm.
2. **Simscape Multibody** — plant model imported from CAD (`smimport`).
3. **Simulink** — closed-loop PID position control with saturation and anti-windup.
4. **MATLAB** — forward/inverse kinematics, trajectory generation, and a slider GUI.
5. **ROS 2 + Gazebo** — the same robot rebuilt from its own CAD meshes, writing "AHMED" (495-point trajectory) and drawing a star.

## Features

- Forward & inverse kinematics (analytic, elbow-up/elbow-down)
- DH parameters and workspace analysis
- Closed-loop PID position control (all 4 joints)
- MATLAB GUI with live joint sliders and Cartesian (Inverse) control
- Fuzzy vs PID comparison script
- ROS 2 packages: name-writing and star-drawing in Gazebo
- Real CAD geometry and colours in every simulation

## Specifications

| Parameter | Value |
|---|---|
| Degrees of freedom | 4 (R-R-P-R) |
| Link 1 length (L1) | 360 mm |
| Link 2 length (L2) | 490 mm |
| Reach | 130–850 mm |
| Joint limits q1 / q2 | ±145° |
| Prismatic stroke (Pz) | 0–150 mm |
| Wrist rotation (q4) | ±180° |
| Trajectory (AHMED) | 495 points |

## Repository Structure

```text
├── images/            Demo screenshots
├── matlab/            Kinematics, dynamics, PID & fuzzy scripts
│   └── simscape/      Simscape model (c.slx), GUI and PID builder
├── ros2/
│   ├── scara_writes_ahmed/   ROS 2 package: writes "AHMED"
│   └── idea2_star_drawing/   ROS 2 package: draws a star
├── solidworks/        Assembly STEP + per-part STL meshes
├── report/            Full project report (PDF)
└── video/             Demo montage (MP4)
```

## How to Run

### MATLAB / Simulink / Simscape

```matlab
cd matlab/simscape
fix_c_model        % prepare the Simscape model
scara_gui          % slider + inverse-kinematics GUI
build_scara2_pid   % build closed-loop PID model (c_PID.slx)
pid_gui            % PID reference GUI
```

### ROS 2 + Gazebo

```bash
colcon build --packages-select scara_writes_ahmed
source install/setup.bash
ros2 launch scara_writes_ahmed write_ahmed.launch.py
```

## Results

- PID scope tracking verified at 30° (0.52 rad) with reference/actual overlap.
- Fuzzy vs PID (single joint): Fuzzy 30.00° final, 0% overshoot; PID 29.99° final.
- In Gazebo, the robot writes "AHMED" and draws a complete five-point star.

## Limitations

- Simulation only — no physical hardware yet.
- Pen ink in Gazebo is spawned segments, not a physics trace.
- Multi-angle video uses sequential deterministic runs, not simultaneous cameras.
- Gazebo runs below real time on the development laptop (visible lag).

## Author

**Ahmed Atef Erfan Ibrahim** — Mechatronics Engineering, Benha University.

Next step: real hardware. 🤖
