function experiment = open_experiment(name)
%OPEN_EXPERIMENT Select one independent model. Does not start simulation.
% From the repository root: experiment = open_experiment("proposed");
arguments
    name (1,1) string
end
root = fileparts(mfilename('fullpath'));
cases = public_cases();
index = find([cases.name] == name);
assert(isscalar(index),'Unknown experiment. Use one of: %s',join([cases.name],', '));
experiment = cases(index);
modelFile = fullfile(experiment.folder,'model.slx');
if bdIsLoaded('model')
    assert(strcmp(get_param('model','SimulationStatus'),'stopped'), ...
        'Stop the current simulation before changing experiments.');
    if ~strcmpi(get_param('model','FileName'),modelFile)
        assert(strcmp(get_param('model','Dirty'),'off'), ...
            'Save or close the current model before changing experiments.');
        close_system('model',0);
    end
end
% Never add every experiment recursively: their S-functions share names.
entries = strsplit(path,pathsep);
for k = 1:numel(cases)
    if any(strcmpi(entries,cases(k).folder))
        rmpath(cases(k).folder);
    end
end
addpath(root,fullfile(root,'plotting'));
cd(experiment.folder);
addpath(experiment.folder,'-begin');
clear controller_F1 controller_F2 controller_F3 controller_F4
clear estimator_F1 estimator_F2 estimator_F3 estimator_F4
clear system_F1 system_F2 system_F3 system_F4 leader
clear paper3_sampling_period paper3_plot_run assert_no_fault_case
rehash;
names = {'leader','paper3_sampling_period','paper3_plot_run'};
for i = 1:4
    names = [names,{sprintf('controller_F%d',i),sprintf('estimator_F%d',i), ...
        sprintf('system_F%d',i)}]; %#ok<AGROW>
end
for k = 1:numel(names)
    assert(strcmpi(which(names{k}),fullfile(experiment.folder,[names{k} '.m'])), ...
        'Wrong function resolved for %s.',names{k});
end
assert(abs(paper3_sampling_period()-experiment.samplingPeriod)<1e-12);
open_system(modelFile);
fprintf('Selected %s; sensing interval %.3f s. No simulation started.\n', ...
    name,experiment.samplingPeriod);
end
