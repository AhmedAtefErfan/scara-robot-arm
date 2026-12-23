function fuzzy_vs_pid()
%FUZZY_VS_PID Compare PID and fuzzy PD control on joint q1.
%   Plant: second-order joint, J = 8 kg m^2, b = 4. Target step 30 deg.
%   Fuzzy: Mamdani, inputs error and error derivative, output torque,
%   5x5 rule base (NB NS Z PS PB), implemented manually (no toolbox).
J = 8; b = 4; dt = 0.001; T = 10; t = 0:dt:T;
target = deg2rad(30);

% --- PID ---
Kp = 160; Ki = 70; Kd = 120;
q = 0; qd = 0; int_e = 0; q_pid = zeros(size(t));
for i = 1:numel(t)
    e = target - q; int_e = int_e + e*dt;
    u = Kp*e + Ki*int_e - Kd*qd;
    u = max(-700,min(700,u));
    qdd = (u - b*qd)/J; qd = qd + qdd*dt; q = q + qd*dt;
    q_pid(i) = q;
end

% --- Fuzzy PD (manual Mamdani, no toolbox needed) ---
centers = [-1 -0.5 0 0.5 1];
rules = zeros(5,5);
for i = 1:5
    for j = 1:5
        rules(i,j) = max(1,min(5,i+j-3));
    end
end
q = 0; qd = 0; e_prev = target; q_fz = zeros(size(t));
for i = 1:numel(t)
    e = target - q; de = (e - e_prev)/dt; e_prev = e;
    u = 700 * fuzzy_eval(max(-1,min(1,e/0.5)),max(-1,min(1,de/2)),centers,rules);
    qdd = (u - b*qd)/J; qd = qd + qdd*dt; q = q + qd*dt;
    q_fz(i) = q;
end

figure; plot(t,rad2deg(q_pid),'b',t,rad2deg(q_fz),'r', ...
    t,30*ones(size(t)),'k--','LineWidth',1.5);
xlabel('Time (s)'); ylabel('q1 (deg)');
legend('PID','Fuzzy PD','Target'); grid on;
title('PID vs Fuzzy position control, q1 step 30 deg');
fprintf('PID final %.2f deg, Fuzzy final %.2f deg (target 30)\n', ...
    rad2deg(q_pid(end)),rad2deg(q_fz(end)));
end

function out = fuzzy_eval(x,y,centers,rules)
mu_x = max(0,1-abs(x-centers)/0.5);
mu_y = max(0,1-abs(y-centers)/0.5);
num = 0; den = 0;
for i = 1:5
    for j = 1:5
        w = min(mu_x(i),mu_y(j));
        num = num + w*centers(rules(i,j));
        den = den + w;
    end
end
if den == 0, out = 0; else, out = num/den; end
end
