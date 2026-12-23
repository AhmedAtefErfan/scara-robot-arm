function [qd, qdDot] = quintic_trajectory(t, q0, qf, T)
%QUINTIC_TRAJECTORY  Smooth 5th-order joint trajectory (zero end vel/acc).
if t >= T
    qd = qf; qdDot = zeros(4,1); return;
end
s = t/T;
h  = 10*s^3 - 15*s^4 + 6*s^5;
hd = (30*s^2 - 60*s^3 + 30*s^4) / T;
qd = q0 + (qf-q0)*h;
qdDot = (qf-q0)*hd;
end
