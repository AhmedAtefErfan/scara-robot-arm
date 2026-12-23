# 4-DoF SCARA Robot — SolidWorks, MATLAB/Simulink/Simscape & ROS 2

**Author:** Ahmed Atef Erfan Ibrahim — Mechatronics Engineering, Benha University, Faculty of Engineering at Shoubra.

A 4-DoF SCARA robot designed in SolidWorks, modelled and controlled in MATLAB / Simulink / Simscape Multibody, and simulated in ROS 2 + Gazebo where it writes the name **AHMED** and draws a star.

📄 Report PDF, 🎬 montage video and the Simscape model `c.slx` are binary files — download them from the repository Releases (or the Drive folder below).
☁️ All videos on Google Drive: https://drive.google.com/drive/folders/1D03qwiDv2MUJgbCPGfmoNiRTyXhJ_zZr

## The four parts in the video

1. **SolidWorks design** — the SCARA assembly (`Assem3`) modelled part by part: base, link2, link3, vertical shaft (link4) and tool.
2. **MATLAB GUI + PID** — slider GUI and inverse-kinematics input driving the Simscape Multibody model, plus closed-loop PID position control per joint.
3. **ROS 2 — writing AHMED** — the same CAD geometry in Gazebo following a 495-point trajectory with pen lifts between strokes, shown from several camera angles.
4. **ROS 2 — star drawing** — one continuous five-point star trajectory.

## Robot specs

| Item | Value |
|---|---|
| Type | SCARA, 4 DoF (R-R-P-R) |
| Link lengths | L1 = 360 mm, L2 = 490 mm |
| Reach | 130–850 mm (geometric) |
| Joint limits | q1, q2 ±145°, Pz 0–150 mm, q4 ±180° |
| Kinematics | Analytic FK/IK, cosine law, elbow selection |
| Control | PID per joint (Simulink), Fuzzy vs PID comparison script |
| Tools | SolidWorks, MATLAB R2025b, Simulink, Simscape Multibody, ROS 2 Jazzy, Gazebo |

## Repository layout

```
report/       SCARA_Robot_Montage_Report_Ahmed_Atef.pdf
video/        SCARA_Robot_Montage_Ahmed_Atef.mp4
solidworks/   SCARA_Assembly_Assem3.STEP + stl/ (5 per-part STL files)
matlab/       fk_scara.m, ik_scara.m, parameters.m, main.m,
              fuzzy_vs_pid.m, simulate_pid.m, quintic_trajectory.m, scara_dynamics.m
matlab/simscape/  c.slx (Simscape model), c_DataFile.m, c.xml,
              build_scara2_pid.m, scara_gui.m, pid_gui.m,
              fix_c_model.m, fix_robot_colors.m, 5 STEP part files
ros2/scara_writes_ahmed/   ROS 2 package: writes AHMED in Gazebo
ros2/idea2_star_drawing/   ROS 2 package: draws a star
```

## How to run

**MATLAB / Simscape** (MATLAB R2025b + Simscape Multibody):
```matlab
cd matlab/simscape
fix_c_model        % joint/tool settings
fix_robot_colors   % original SolidWorks colours
scara_gui          % sliders + inverse kinematics
build_scara2_pid   % builds c_PID.slx (closed-loop PID)
pid_gui            % PID reference sliders
```
Keep `c.slx`, `c_DataFile.m` and the five STEP files in the same folder — the model references them by relative name.

**ROS 2** (ROS 2 Jazzy + Gazebo):
```bash
colcon build --packages-select scara_writes_ahmed
source install/setup.bash
ros2 launch scara_writes_ahmed write_ahmed.launch.py
```

## Honest limitations

- Simulation only — no physical hardware yet.
- In Gazebo the pen is an added accessory and the ink is spawned line segments, not a physics pen trace.
- Multi-angle shots were recorded in sequential deterministic runs (one camera per run), then edited together.
- Gazebo ran below real time on the recording laptop, so videos are time-compressed and some lag remains visible.
- Fuzzy control is a MATLAB script comparison on one joint (`fuzzy_vs_pid.m`), not Simulink blocks; PID is the controller in the model.
- The included `c.slx` is the fixed version (relative data-file path, Pz unit in metres, joint limits enabled); verify it on your MATLAB R2025b before relying on it.

---

# روبوت SCARA بأربع درجات حرية — SolidWorks وMATLAB وROS 2

**إعداد:** أحمد عاطف عرفان إبراهيم — هندسة ميكاترونيكس، جامعة بنها، كلية الهندسة بشبرا.

روبوت SCARA صُمم في SolidWorks، واتعمل له نموذج وتحكم PID في MATLAB / Simulink / Simscape، ومحاكاة في ROS 2 + Gazebo بيكتب فيها اسم **AHMED** وبيرسم نجمة.

## أجزاء الفيديو الأربعة

1. **تصميم SolidWorks** — تجميعة الروبوت جزء جزء: القاعدة والوصلات والعمود الرأسي والأداة.
2. **واجهة MATLAB + PID** — سلايدرز وكينماتيكس عكسية على نموذج Simscape، وتحكم PID مغلق لكل مفصل.
3. **ROS 2 — كتابة AHMED** — نفس هندسة الكاد في Gazebo على مسار 495 نقطة مع رفع القلم بين الحروف.
4. **ROS 2 — رسم نجمة** — مسار واحد متصل لنجمة خماسية.

## مواصفات الروبوت

- النوع: SCARA، 4 درجات حرية (R-R-P-R)
- أطوال الوصلات: L1 = 360 مم، L2 = 490 مم، المدى 130–850 مم
- حدود المفاصل: q1 وq2 ‏±145°، الحركة الرأسية 0–150 مم، q4 ‏±180°

## حدود بأمانة

- محاكاة فقط، لسه مفيش هاردوير فعلي.
- القلم في Gazebo إضافة، والحبر قطع مرسومة مش أثر فيزيائي.
- زوايا التصوير اتسجلت في تشغيلات متتالية واتمنتجت، والفيديوهات مضغوطة زمنياً عشان اللاج.
- الفازي مقارنة باسكريبت على مفصل واحد، والـPID هو المتحكم في النموذج.

كل الفيديوهات على درايف: https://drive.google.com/drive/folders/1D03qwiDv2MUJgbCPGfmoNiRTyXhJ_zZr
