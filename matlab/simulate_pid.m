function out = simulate_pid(p)
%SIMULATE_PID  Closed-loop PID position control simulation.
% A disturbance torque/force is applied between t = 5.5 s and 6.0 s
% to test disturbance rejection after the robot reaches the target.
qf = ik_scara(p.target, p, +1);
N = round(p.Tend/p.dt) + 1;
t = (0:N-1)'*p.dt;
Q = zeros(N,4); Qd = zeros(N,4); E = zeros(N,4); Tau = zeros(N,4);
q = p.q0; qDot = zeros(4,1); eInt = zeros(4,1);
for k = 1:N
    [qDes, qDesDot] = quintic_trajectory(t(k), p.q0, qf, p.Tmove);
    e = qDes - q;
    eDot = qDesDot - qDot;
    tauUnsat = p.Kp.*e + p.Ki.*eInt + p.Kd.*eDot;
    tauUnsat(3) = tauUnsat(3) - p.m3*p.g;   % gravity feedforward (q3 positive down)
    tau = max(-p.tauMax, min(p.tauMax, tauUnsat));
    % Conditional-integration anti-windup
    free = abs(tauUnsat) <= p.tauMax;
    eInt(free) = eInt(free) + e(free)*p.dt;
    dist = zeros(4,1);
    if t(k) >= 5.5 && t(k) < 6.0
        dist = [1.2; -0.7; 8; 0.15];
    end
    qdd = scara_dynamics(q, qDot, tau + dist, p);
    qDot = qDot + qdd*p.dt;
    q = q + qDot*p.dt;
    Q(k,:) = q'; Qd(k,:) = qDes'; E(k,:) = e'; Tau(k,:) = tau';
end
out.t = t; out.q = Q; out.qDes = Qd; out.e = E; out.tau = Tau;
out.qTarget = qf;
out.finalPose = fk_scara(Q(end,:)', p);
end
