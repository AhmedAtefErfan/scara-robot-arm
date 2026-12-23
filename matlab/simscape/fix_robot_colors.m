function fix_robot_colors()
%FIX_ROBOT_COLORS Restore the original SolidWorks colours in model 'c'.
%   Part1/link2 black, link3 maroon, link4 gold shaft, tool grey.
model = 'c';
load_system(model);
try, set_param(model,'SimulationCommand','stop'); pause(1); catch, end
colors = struct( ...
    'Part1_1_RIGID',[0.08 0.08 0.10], ...
    'link2_1_RIGID',[0.15 0.15 0.17], ...
    'link3_1_RIGID',[0.45 0.12 0.18], ...
    'link4_1_RIGID',[0.83 0.62 0.15], ...
    'last_coo_1_RIGID',[0.55 0.57 0.60]);
names = fieldnames(colors);
for i = 1:numel(names)
    solids = find_system([model '/' names{i}],'LookUnderMasks','all', ...
        'FollowLinks','on','BlockType','SubSystem');
    blocks = find_system([model '/' names{i}],'LookUnderMasks','all','FollowLinks','on');
    for b = 1:numel(blocks)
        try
            set_param(blocks{b},'VisualColor',mat2str(colors.(names{i})));
        catch
        end
    end
    fprintf('%s coloured.\n',names{i});
end
save_system(model);
fprintf('Robot colours restored. Run the model and press Fit.\n');
end
