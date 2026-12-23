function p = parameters()
%PARAMETERS  Physical and controller parameters of the 4-DoF SCARA robot.
% Joint order: q = [q1 (rad); q2 (rad); q3 (m, downward); q4 (rad)]
p.L1 = 0.30;          % link 1 length [m]
p.L2 = 0.25;          % link 2 length [m]
p.baseHeight = 0.35;  % tool height when q3 = 0 [m]
p.m1 = 1.2;           % link 1 mass [kg]
p.m2 = 0.8;           % link 2 mass [kg]
p.lc1 = 0.15;         % link 1 centre of mass from joint 1 [m]
p.lc2 = 0.125;        % link 2 centre of mass from joint 2 [m]
p.I1 = p.m1*p.L1^2/12;
p.I2 = p.m2*p.L2^2/12;
p.m3 = 2.5;           % moving mass of the prismatic axis [kg]
p.I4 = 0.004;         % wrist inertia [kg.m^2]
p.g = 9.81;
p.friction = [0.25; 0.15; 18; 0.05];      % viscous friction
% Independent-joint PID gains (tuned in simulation, see Report.pdf)
p.Kp = [25; 14; 600; 1.8];
p.Ki = [25; 18; 700; 2.0];
p.Kd = [3.0; 2.0; 70; 0.18];
p.tauMax = [15; 10; 90; 2.5];             % actuator limits
p.qMin = [deg2rad(-170); deg2rad(-150); 0;    deg2rad(-170)];  % joint limits
p.qMax = [deg2rad( 170); deg2rad( 150); 0.25; deg2rad( 170)];
p.q0 = [-0.60; 0.90; 0.05; 0.30];         % start configuration
p.target = [0.35; 0.20; 0.15; 0];         % x, y, z [m], phi [rad]
p.Tmove = 4;                              % trajectory duration [s]
p.Tend = 10;                              % simulation duration [s]
p.dt = 0.001;
end
