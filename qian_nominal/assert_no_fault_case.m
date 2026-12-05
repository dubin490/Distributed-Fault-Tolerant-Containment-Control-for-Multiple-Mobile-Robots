function assert_no_fault_case(modelName)
% Reject accidental resolution to another case's identically named files.
% Legacy function name retained for the unchanged model InitFcn.
% This checks file paths only; actuator faults are enabled in this copy.
folder=fileparts(get_param(modelName,'FileName'));
assert(strcmpi(pwd,folder),'Set Current Folder to the intended case before running.');
names={'leader','paper3_sampling_period','paper3_plot_run'};
for i=1:4
    names=[names,{sprintf('system_F%d',i),sprintf('estimator_F%d',i), ...
        sprintf('controller_F%d',i)}]; %#ok<AGROW>
end
if exist(fullfile(folder,'qian_nominal_controller.m'),'file')
    names=[names,{'qian_nominal_controller','qian_transverse_kinematics'}];
end
for j=1:numel(names)
    assert(strcmpi(which(names{j}),fullfile(folder,[names{j} '.m'])), ...
        'Wrong file on the MATLAB path: %s. Reopen the intended case.',names{j});
end
end
