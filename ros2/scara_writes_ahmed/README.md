# SCARA writes AHMED

Ahmed Atef Erfan Ibrahim - 4-DoF SCARA robot designed in SolidWorks, brought into
ROS 2 Jazzy + Gazebo from his own STL parts. Inverse kinematics (L1=360 mm,
L2=490 mm), 495-point pen trajectory with lift between strokes, arm parks away
at the end so the full name is visible. Pen is an added accessory; ink is
spawned segments, not a physics trace.

## Run
```bash
mkdir -p ~/scara_ws/src && cp -r scara_writes_ahmed ~/scara_ws/src/
cd ~/scara_ws && colcon build --packages-select scara_writes_ahmed
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch scara_writes_ahmed write_ahmed.launch.py
```
Videos: `scara_writes_ahmed_v2.mp4`, `scara_montage_linkedin.mp4`.
