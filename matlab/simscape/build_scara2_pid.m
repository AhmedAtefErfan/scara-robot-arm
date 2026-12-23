function build_scara2_pid()
%BUILD_SCARA2_PID Add closed-loop PID position control to model 'c'.
% Run from the folder containing c.slx. Creates c_PID.slx.
% Gains scaled to the aluminium masses in c_DataFile.m.

mdl = 'c_PID';
if bdIsLoaded(mdl), close_system(mdl,0); end % allow re-running (trial, then defense)
copyfile('c.slx',[mdl '.slx']);
load_system(mdl);
set_param(mdl,'StopTime','10');

% Remove the old slider chain that drives the joints by motion input
old = {'Constant','Constant1','Constant2','Constant3','Gain','Gain1','Gain2','Gain3', ...
       sprintf('Slider\nGain'),sprintf('Slider\nGain1'),sprintf('Slider\nGain2'), ...
       sprintf('Slider\nGain3'),sprintf('Simulink-PS\nConverter'), ...
       sprintf('Simulink-PS\nConverter1'),sprintf('Simulink-PS\nConverter2'), ...
       sprintf('Simulink-PS\nConverter3')};
for i = 1:numel(old)
    try, delete_block([mdl '/' old{i}]); catch, end
end
ln = find_system(mdl,'FindAll','on','SearchDepth',1,'Type','line','Connected','off');
for i = 1:numel(ln)
    if ishandle(ln(i)), delete_line(ln(i)); end
end

% Extra tool joint is not controlled: hold it with a spring/damper
set_param([mdl '/Revolute2'],'TorqueActuationMode','NoTorque', ...
    'SpringStiffness','5','DampingCoefficient','0.05');

% Joint setup: torque/force input + position sensing
cfg_rev([mdl '/Revolute1']);
cfg_rev([mdl '/Revolute']);
cyl = [mdl '/Cylindrical'];
set_param(cyl,'RzTorqueActuationMode','InputTorque', ...
    'RzMotionActuationMode','ComputedMotion','RzSensePosition','on', ...
    'PzTorqueActuationMode','InputTorque', ...
    'PzMotionActuationMode','ComputedMotion','PzSensePosition','on');

names  = {'q1','q2','Pz','Rz'};
target = [30, -20, 0.05, 45];            % deg, deg, m, deg
Kp = [160, 80, 1000, 1.6];
Ki = [70, 40, 800, 1.0];
Kd = [120, 50, 60, 0.2];
lim = [700, 400, 150, 10];
ff  = [0, 0, 15.6, 0];                   % gravity feedforward on Pz
tauPort = {{[mdl '/Revolute1'],'t_in'},{[mdl '/Revolute'],'t_in'}, ...
           {cyl,'fz_in'},{cyl,'tz_in'}};
posPort = {{[mdl '/Revolute1'],'q_out'},{[mdl '/Revolute'],'q_out'}, ...
           {cyl,'pz_out'},{cyl,'qz_out'}};
units = {'rad','rad','m','rad'};     % gains are per rad / per m
target([1 2 4]) = deg2rad(target([1 2 4]));

for k = 1:4
    y = 100 + (k-1)*120; nm = names{k};
    ref = add_block('simulink/Sources/Constant',[mdl '/ref_' nm], ...
        'Value',num2str(target(k)),'Position',[40 y 80 y+30]);
    psq = add_block('nesl_utility/PS-Simulink Converter', ...
        [mdl '/PS_q_' nm],'Position',[40 y+50 90 y+80]);
    set_param(psq,'Unit',units{k});
    connect_named(posPort{k}{1},posPort{k}{2},psq);
    err = add_block('simulink/Math Operations/Sum',[mdl '/err_' nm], ...
        'Inputs','+-','Position',[160 y 180 y+30]);
    add_line(mdl,get_param(ref,'PortHandles').Outport(1), ...
                 get_param(err,'PortHandles').Inport(1));
    add_line(mdl,get_param(psq,'PortHandles').Outport(1), ...
                 get_param(err,'PortHandles').Inport(2));
    pid = add_block('simulink/Continuous/PID Controller',[mdl '/PID_' nm], ...
        'Position',[230 y 300 y+30]);
    set_param(pid,'Controller','PID','P',num2str(Kp(k)), ...
        'I',num2str(Ki(k)),'D',num2str(Kd(k)),'N','50', ...
        'LimitOutput','on','UpperSaturationLimit',num2str(lim(k)), ...
        'LowerSaturationLimit',num2str(-lim(k)),'AntiWindupMode','clamping');
    add_line(mdl,get_param(err,'PortHandles').Outport(1), ...
                 get_param(pid,'PortHandles').Inport(1));
    ffBlk = add_block('simulink/Sources/Constant',[mdl '/FF_' nm], ...
        'Value',num2str(ff(k)),'Position',[230 y+50 270 y+75]);
    sumU = add_block('simulink/Math Operations/Sum',[mdl '/sumU_' nm], ...
        'Inputs','++','Position',[350 y 370 y+30]);
    add_line(mdl,get_param(pid,'PortHandles').Outport(1), ...
                 get_param(sumU,'PortHandles').Inport(1));
    add_line(mdl,get_param(ffBlk,'PortHandles').Outport(1), ...
                 get_param(sumU,'PortHandles').Inport(2));
    sps = add_block('nesl_utility/Simulink-PS Converter', ...
        [mdl '/SPS_u_' nm],'Position',[430 y 480 y+30]);
    if k == 3, u = 'N'; else, u = 'N*m'; end
    try, set_param(sps,'Unit',u); catch, end
    add_line(mdl,get_param(sumU,'PortHandles').Outport(1), ...
                 get_param(sps,'PortHandles').Inport(1));
    connect_named(tauPort{k}{1},tauPort{k}{2},sps);
    scope = add_block('simulink/Sinks/Scope',[mdl '/Scope_' nm], ...
        'NumInputPorts','2','Position',[160 y+50 200 y+85]);
    add_line(mdl,get_param(ref,'PortHandles').Outport(1), ...
                 get_param(scope,'PortHandles').Inport(1));
    add_line(mdl,get_param(psq,'PortHandles').Outport(1), ...
                 get_param(scope,'PortHandles').Inport(2));
end

save_system(mdl);
fprintf('Saved %s.slx. Run it and open Scope_q1 etc.\n',mdl);
end

function cfg_rev(blk)
set_param(blk,'TorqueActuationMode','InputTorque', ...
    'MotionActuationMode','ComputedMotion','SensePosition','on');
end

function connect_named(blk,portName,converter)
cp = simscape.connectionPortProperties(converter);
simscape.addConnection(blk,portName,converter,cp(1).Name);
end
