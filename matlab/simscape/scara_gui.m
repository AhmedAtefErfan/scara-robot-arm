function scara_gui(model)
%SCARA_GUI Joint sliders + corrected inverse kinematics for the SCARA model.
%   scara_gui            uses model 'c'
%   scara_gui('SCARA2')  uses the named model (must be open or on path)
%
% Sliders write into the Gain blocks that feed the Simulink-PS converters:
%   q1 -> Slider Gain, q2 -> Slider Gain3, q3(Pz) -> Slider Gain2, q4(Rz) -> Slider Gain1
% If your wiring differs, swap the names in gainBlocks below.
% Link lengths measured from the imported model (mm): L1 = 360, L2 = 490.

if nargin < 1, model = 'c'; end
gainBlocks = {sprintf('Slider\nGain'),sprintf('Slider\nGain3'), ...
              sprintf('Slider\nGain2'),sprintf('Slider\nGain1')}; % q1 q2 Pz Rz
L1 = 360; L2 = 490;                            % mm

load_system(model);
for gb = {'Gain','Gain1','Gain2','Gain3'}
    try, set_param([model '/' gb{1}],'Gain','1'); catch, end
end
fig = uifigure('Name','SCARA Robot Arm Position Control', ...
               'Position',[200 200 560 520]);
uilabel(fig,'Position',[20 475 520 30],'FontSize',16,'FontWeight','bold', ...
        'Text','4-DoF SCARA — Joint Control');

names  = {'q1 (deg)','q2 (deg)','q3 Pz (mm)','q4 Rz (deg)'};
limits = {[-145 145],[-145 145],[-50 150],[-180 180]};
sliders = gobjects(1,4); labels = gobjects(1,4);
for k = 1:4
    y = 430 - (k-1)*55;
    uilabel(fig,'Position',[20 y 90 22],'Text',names{k});
    sliders(k) = uislider(fig,'Position',[120 y+10 300 3], ...
        'Limits',limits{k},'Value',0, ...
        'ValueChangedFcn',@(s,~) onSlider(k,s.Value));
    labels(k) = uilabel(fig,'Position',[440 y 80 22],'Text','0');
end

uilabel(fig,'Position',[20 195 520 22],'FontWeight','bold', ...
        'Text','Inverse kinematics target (mm, deg)');
fields = gobjects(1,4);
fnames = {'px','py','pz','phi'};
for k = 1:4
    x = 20 + (k-1)*135;
    uilabel(fig,'Position',[x 165 40 22],'Text',fnames{k});
    fields(k) = uieditfield(fig,'numeric','Position',[x+40 165 80 22],'Value',0);
end
fields(1).Value = 500; fields(2).Value = 200;

uibutton(fig,'Position',[20 110 150 35],'Text','Inverse', ...
         'ButtonPushedFcn',@(~,~) onInverse());
uibutton(fig,'Position',[190 110 150 35],'Text','Run', ...
         'ButtonPushedFcn',@(~,~) set_param(model,'SimulationCommand','start'));
uibutton(fig,'Position',[360 110 150 35],'Text','Reset', ...
         'ButtonPushedFcn',@(~,~) onReset());
status = uilabel(fig,'Position',[240 60 300 40],'Text','Starting simulation...');
% Auto-start so sliders move the robot live.
try
    set_param(model,'StopTime','inf','PacingRate','1');
    if ~strcmp(get_param(model,'SimulationStatus'),'running')
        set_param(model,'SimulationCommand','start');
    end
    status.Text = 'Simulation running — move any slider.';
catch ME
    status.Text = ['Could not auto-start: ' ME.message];
end

    function onSlider(k,val)
        labels(k).Text = sprintf('%.1f',val);
        if k == 3
            gain = val/1000;          % mm -> m for Pz
        else
            gain = deg2rad(val);      % joint ports expect radians
        end
        set_param([model '/' gainBlocks{k}],'gain',num2str(gain));
    end

    function onInverse()
        px = fields(1).Value; py = fields(2).Value;
        pz = fields(3).Value; phi = fields(4).Value;
        R = hypot(px,py);             % correct: not L1+L2
        if R > L1+L2 || R < abs(L1-L2)
            status.Text = sprintf('Target unreachable: R = %.0f mm, reach %d-%d mm.', ...
                                  R,abs(L1-L2),L1+L2);
            return
        end
        c2 = max(-1,min(1,(px^2+py^2-L1^2-L2^2)/(2*L1*L2)));
        q2 = atan2(-sqrt(1-c2^2),c2); % elbow solution
        q1 = atan2(py,px) - atan2(L2*sin(q2),L1+L2*cos(q2));
        q4 = deg2rad(phi) - q1 - q2;
        wrap = @(a) atan2(sin(a),cos(a));
        vals = [rad2deg(wrap(q1)),rad2deg(q2),pz,rad2deg(wrap(q4))];
        for k = 1:4
            if vals(k) < limits{k}(1) || vals(k) > limits{k}(2)
                status.Text = sprintf('%s = %.1f is outside its limits.',names{k},vals(k));
                return
            end
        end
        for k = 1:4
            sliders(k).Value = vals(k);
            onSlider(k,sliders(k).Value);
        end
        status.Text = sprintf('q1=%.1f  q2=%.1f  Pz=%.0f  q4=%.1f',vals);
    end

    function onReset()
        for k = 1:4
            sliders(k).Value = 0; onSlider(k,0);
        end
        status.Text = 'Reset to zero.';
    end
end
