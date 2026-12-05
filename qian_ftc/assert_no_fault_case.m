function assert_no_fault_case(modelName)
% Check the implemented FTC copy before a user-authorized run.
% Static tests passed; closed-loop performance has not yet been validated.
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
for j=1:numel(names)
    assert(strcmpi(which(names{j}),fullfile(folder,[names{j} '.m'])), ...
        'Wrong file on the MATLAB path: %s. Reopen the intended case.',names{j});
end
for i=1:4
    controller=str2func(sprintf('controller_F%d',i));
    network=controller([],[],[],'configuration');
    assert(strcmp(network.layoutVersion,'qian-cmnn-3x7x2-v1'), ...
        'Unsupported CMNN state layout; update the saved-data reader together with the controller.');
end
end
