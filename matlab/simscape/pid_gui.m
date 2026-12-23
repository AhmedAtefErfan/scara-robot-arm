function pid_gui()
%PID_GUI Set PID targets for the c_PID model from sliders.
%   Run build_scara2_pid first, then pid_gui. Sliders write the ref_*
%   Constant blocks; the closed PID loops drive the joints to them.
model = 'c_PID';
load_system(model);
refs  = {'ref_q1','ref_q2','ref_Pz','ref_Rz'};
names = {'q1 target (deg)','q2 target (deg)','Pz target (mm)','q4 target (deg)'};
limits = {[-145 145],[-145 145],[0 200],[-180 180]};
init = [30 -20 50 45];

fig = uifigure('Name','SCARA PID Position Control','Position',[200 200 560 360]);
uilabel(fig,'Position',[20 315 520 30],'FontSize',16,'FontWeight','bold', ...
        'Text','PID targets — closed loop drives the joints');
for k = 1:4
    y = 270 - (k-1)*55;
    uilabel(fig,'Position',[20 y 140 22],'Text',names{k});
    uislider(fig,'Position',[170 y+10 280 3],'Limits',limits{k},'Value',init(k), ...
        'ValueChangedFcn',@(s,~) onSlider(k,s.Value));
end
uibutton(fig,'Position',[20 30 150 35],'Text','Run', ...
    'ButtonPushedFcn',@(~,~) set_param(model,'SimulationCommand','start'));
uilabel(fig,'Position',[190 30 350 35], ...
    'Text','Move a slider, watch Scope_q1 etc.');

    function onSlider(k,val)
        if k == 3
            v = val/1000;             % mm -> m
        else
            v = deg2rad(val);         % deg -> rad
        end
        set_param([model '/' refs{k}],'Value',num2str(v));
    end
end
