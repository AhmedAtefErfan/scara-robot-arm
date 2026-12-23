%% MEC460 - Robot Arm Position Control (4-DoF SCARA)
% Run this file first. It tests FK/IK, simulates PID position control,
% prints the results and plots tracking / error / effort / path.
clear; clc; close all;
p = parameters();
run_tests();
out = simulate_pid(p);
fprintf('\nTarget pose  x=%.3f y=%.3f z=%.3f phi=%.3f\n', p.target);
fprintf('Target joints q1=%.2f deg, q2=%.2f deg, q3=%.1f mm, q4=%.2f deg\n', ...
    rad2deg(out.qTarget(1)), rad2deg(out.qTarget(2)), ...
    out.qTarget(3)*1000, rad2deg(out.qTarget(4)));
fprintf('Final pose   x=%.4f y=%.4f z=%.4f phi=%.4f\n', out.finalPose);
move = out.t <= p.Tmove;
fprintf('Max tracking error during motion: q1=%.3f deg, q2=%.3f deg, q3=%.2f mm, q4=%.3f deg\n', ...
    rad2deg(max(abs(out.e(move,1)))), rad2deg(max(abs(out.e(move,2)))), ...
    max(abs(out.e(move,3)))*1000, rad2deg(max(abs(out.e(move,4)))));
plot_results(out, p);
animate_scara(out, p);
