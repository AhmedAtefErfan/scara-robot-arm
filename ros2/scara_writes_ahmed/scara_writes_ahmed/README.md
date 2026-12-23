# SCARA writes AHMED — ROS 2 Jazzy + Gazebo
Ahmed's own 4-DoF SCARA (his SolidWorks per-part STLs, his mass/COM values)
writing AHMED on a board. Joint axes derived from the STL assembly geometry:
base centre, elbow (L1=360 mm), shaft (L2=490 mm); mesh centroids match his
SolidWorks macro COM x-values (link2 145.79 mm, link3 172.91 mm).

Run:
  source /opt/ros/jazzy/setup.bash
  source ~/scara_ws/install/setup.bash
  ros2 launch scara_writes_ahmed write_ahmed.launch.py
Optional faster:  ... speed_scale:=2.0

Ending (v2): after the D the pen lifts, the arm parks at q1=+135 deg,
q2=-135 deg (tool at x=+235, y=+255 mm, clear of the paper which starts
at x=+370 mm) and holds 2.5 s of sim time so the full AHMED is revealed
unobstructed in the final frame. Params: park_q1_deg, park_q2_deg,
park_move_time, park_hold_time.
