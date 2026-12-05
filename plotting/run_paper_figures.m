function result = run_paper_figures(config)
%RUN_PAPER_FIGURES Plot archived Case 1 runs. Does not run or load any model.
% result = run_paper_figures();
% config = figure_config(); config.visible = 'on';
% result = run_paper_figures(config);
arguments
    config (1,1) struct = figure_config()
end
assert(numel(config.runFiles) == 3, 'Specify exactly three archived runs.');
runs = cell(1, 3);
for method = 1:3
    fprintf('Reading %s\n', config.runFiles(method));
    runs{method} = read_comparison_run(config.runFiles(method), ...
        config.stateCounts(method), config.window);
end
% Verify the recorded leaders and physical initial states are common.
for method = 2:3
    for robot = 1:4
        assert(max(abs(runs{method}.robots(robot).state(1,:) - ...
            runs{1}.robots(robot).state(1,:))) < 1e-9, 'Physical initial states differ.');
        referenceTime = runs{1}.leaderTime;
        leaders = interp1(runs{method}.leaderTime, runs{method}.leaders{robot}, referenceTime);
        assert(max(abs(leaders - runs{1}.leaders{robot}), [], 'all') < 1e-7, ...
            'Recorded leader trajectories differ.');
    end
end
if strlength(config.outputFolder) == 0
    stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
    outputFolder = fullfile(config.outputRoot, 'case1_' + stamp);
    assert(~isfolder(outputFolder), 'Output directory already exists.');
else
    outputFolder = config.outputFolder;
end
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end
metrics = compute_comparison_metrics(runs, config);
writetable(metrics, fullfile(outputFolder, 'case1_metrics.csv'));
sourceFiles = config.runFiles;
save(fullfile(outputFolder, 'figure_config.mat'), 'config', 'sourceFiles');
figures = gobjects(1, 4);
figures(1) = plot_case1_trajectories(runs, config);
figures(2) = plot_case1_errors(runs, config);
figures(3) = plot_case1_inputs(runs, config, config.window);
figures(4) = plot_proposed_adaptation(runs{1}, config);
for k = 1:numel(figures)
    export_paper_figure(figures(k), outputFolder, config.figureNames(k));
end
manifest = table(config.methodNames(:), config.runFiles(:), config.stateCounts(:), ...
    'VariableNames', {'Method', 'RecordedData', 'ControllerStateCount'});
writetable(manifest, fullfile(outputFolder, 'data_sources.csv'));
if ~isfolder(fullfile(outputFolder, 'code'))
    mkdir(fullfile(outputFolder, 'code'));
end
copyfile(fullfile(fileparts(mfilename('fullpath')), '*.m'), fullfile(outputFolder, 'code'));
result = struct('outputFolder', outputFolder, 'figures', figures, 'metrics', metrics);
fprintf('Case 1 figures saved to:\n%s\nNo simulation was started.\n', outputFolder);
end
