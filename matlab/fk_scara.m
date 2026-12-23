function pose = fk_scara(q, p)
%FK_SCARA  Forward kinematics. q=[q1;q2;q3;q4] -> [x;y;z;phi]
pose = [p.L1*cos(q(1)) + p.L2*cos(q(1)+q(2));
        p.L1*sin(q(1)) + p.L2*sin(q(1)+q(2));
        p.baseHeight - q(3);
        q(1) + q(2) + q(4)];
end
