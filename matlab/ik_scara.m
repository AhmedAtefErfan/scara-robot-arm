function q = ik_scara(pose, p, elbow)
%IK_SCARA  Inverse kinematics. pose=[x;y;z;phi], elbow=+1 or -1.
if nargin < 3, elbow = 1; end
x = pose(1); y = pose(2);
r2 = x^2 + y^2;
if r2 > (p.L1+p.L2)^2 || r2 < (p.L1-p.L2)^2
    error('Target (%.3f, %.3f) is outside the workspace.', x, y);
end
c2 = (r2 - p.L1^2 - p.L2^2) / (2*p.L1*p.L2);
c2 = max(-1, min(1, c2));
q2 = elbow * acos(c2);
q1 = atan2(y,x) - atan2(p.L2*sin(q2), p.L1 + p.L2*cos(q2));
q3 = p.baseHeight - pose(3);
q4 = pose(4) - q1 - q2;
wrap = @(a) atan2(sin(a), cos(a));   % keep angles inside [-pi, pi]
q = [wrap(q1); q2; q3; wrap(q4)];
tol = 1e-9;
if any(q < p.qMin - tol) || any(q > p.qMax + tol)
    error('Target needs a joint outside its limits (check z and elbow).');
end
end
