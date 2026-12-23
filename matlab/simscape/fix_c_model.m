% Run once from this folder: fixes model c (Revolute2 + smooth live motion)
load_system('c');
set_param('c/Revolute2','TorqueActuationMode','NoTorque', ...
    'SpringStiffness','5','DampingCoefficient','0.05');
b = find_system('c','SearchDepth',1,'RegExp','on','Name','^Simulink-PS');
for i = 1:numel(b)
    set_param(b{i},'FilteringAndDerivatives','filter', ...
        'SimscapeFilterOrder','2','InputFilterTimeConstant','0.5');
end
set_param('c','StopTime','inf','EnablePacing','on','PacingRate','1');
save_system('c');
open_system('c');
disp('Done. Press Run, then move the sliders.');
