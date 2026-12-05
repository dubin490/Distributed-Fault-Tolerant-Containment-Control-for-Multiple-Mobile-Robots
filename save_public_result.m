function destination = save_public_result(out, name)
%SAVE_PUBLIC_RESULT Validate and save an explicitly supplied completed run.
% out = sim('model','ReturnWorkspaceOutputs','on');
% save_public_result(out,experiment.name);
% Never reads potentially stale xout/out variables from the base workspace.
arguments
    out (1,1) Simulink.SimulationOutput
    name (1,1) string
end
cases = public_cases();
index = find([cases.name] == name);
assert(isscalar(index),'Unknown experiment name.');
experiment = cases(index);
assert(bdIsLoaded('model') && strcmp(get_param('model','SimulationStatus'),'stopped'), ...
    'Keep the completed experiment open until its data have been saved.');
assert(strcmpi(get_param('model','FileName'),fullfile(experiment.folder,'model.slx')), ...
    'The selected model does not match the experiment name.');
assert(strcmp(get_param('model','Dirty'),'off'), ...
    'Save the model before archiving its sources.');
destination = experiment.resultFile;
assert(~isfile(destination), ...
    'Result already exists: %s. Move the old result before saving another run.',destination);
source = struct;
names = out.who;
for k = 1:numel(names)
    source.(names{k}) = out.get(names{k});
end
folder = fileparts(destination);
if ~isfolder(folder), mkdir(folder); end
temporary = fullfile(folder,'recorded_data.partial.mat');
cleanup = onCleanup(@()removeTemporary(temporary));
configuration = rmfield(experiment,{'folder','resultFile'});
save(temporary,'source','configuration','-v7.3');
% Validate state layout, full 0-50 s range, finite logs and matching records.
read_comparison_run(temporary,experiment.controllerStates,[0 50]);
snapshot = fullfile(folder,'sources');
if ~isfolder(snapshot), mkdir(snapshot); end
files = [dir(fullfile(experiment.folder,'*.m')); dir(fullfile(experiment.folder,'model.slx'))];
for k = 1:numel(files)
    copyfile(fullfile(experiment.folder,files(k).name),fullfile(snapshot,files(k).name));
end
provenance = struct('experiment',name,'savedAt',datetime('now'), ...
    'matlabRelease',version('-release'),'simulationMetadata',out.SimulationMetadata);
save(fullfile(folder,'provenance.mat'),'provenance');
movefile(temporary,destination);
fprintf('Saved %s\n',destination);
end

function removeTemporary(file)
if isfile(file), delete(file); end
end
