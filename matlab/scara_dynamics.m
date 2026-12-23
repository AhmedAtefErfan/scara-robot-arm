function qdd = scara_dynamics(q, qDot, tau, p)
%SCARA_DYNAMICS  Joint accelerations from applied torques/forces.
% q1,q2: coupled 2-link dynamics in the horizontal plane (no gravity
% torque, because SCARA revolute axes are vertical).
% q3: vertical prismatic axis with gravity. q4: wrist rotation.
c2 = cos(q(2)); s2 = sin(q(2));
a = p.m1*p.lc1^2 + p.m2*(p.L1^2 + p.lc2^2) + p.I1 + p.I2;
b = p.m2*p.L1*p.lc2;
d = p.m2*p.lc2^2 + p.I2;
M = [a+2*b*c2, d+b*c2; d+b*c2, d];
C = [-b*s2*qDot(2), -b*s2*(qDot(1)+qDot(2)); b*s2*qDot(1), 0];
qdd12 = M \ (tau(1:2) - C*qDot(1:2) - p.friction(1:2).*qDot(1:2));
qdd3 = (tau(3) - p.friction(3)*qDot(3) + p.m3*p.g) / p.m3;   % q3 is positive DOWN
qdd4 = (tau(4) - p.friction(4)*qDot(4)) / p.I4;
qdd = [qdd12; qdd3; qdd4];
end
