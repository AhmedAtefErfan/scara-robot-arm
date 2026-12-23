# SCARA Drawing a star

Ahmed Atef Erfan Ibrahim - 4-DoF SCARA robot (SolidWorks CAD) in ROS 2 Jazzy + Gazebo.
Link lengths L1=360 mm, L2=490 mm. Robot meshes are Ahmed's own STL parts.

Single continuous pen trajectory drawing a five-pointed star, ink spawned as thin box segments.

## Run
```bash
mkdir -p ~/scara_ws/src && cp -r scara_ideas ~/scara_ws/src/
cd ~/scara_ws && colcon build --packages-select scara_ideas
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch scara_ideas idea.launch.py scenario:=star speed_scale:=2.5
```
Video: `video.mp4` (front / overhead / close-up camera cuts).
