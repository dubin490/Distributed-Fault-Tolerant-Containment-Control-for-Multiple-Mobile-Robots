function config = figure_config()
%FIGURE_CONFIG Edit data sources and visual settings for Case 1 here.
root = fileparts(mfilename('fullpath'));
base = fileparts(root);
config.runFiles = fullfile(base, [ ...
    "data/proposed/recorded_data.mat", ...
    "data/qian_ftc/recorded_data.mat", ...
    "data/qian_nominal/recorded_data.mat"]);
config.methodNames = ["Proposed", "Qian-based FTC", "Qian-based nominal"];
config.stateCounts = [7, 101, 3];
config.methodColors = [0 114 178; 213 94 0; 204 121 167]/255;
config.robotColors = [0 114 178; 213 94 0; 0 158 115; 204 121 167]/255;
config.methodStyles = {'-', '--', '-.'};
config.robotStyles = {'-', '--', '-.', ':'};
config.robotNames = ["F1", "F2", "F3", "F4"];
config.window = [0, 50];
config.tailWindow = [40, 50];
config.snapshotTimes = [0, 30, 50];
config.detailSnapshotTimes = [2, 10];
config.inputStartWindow = [0, 5];
config.targetErrorLimits = {[], [0, 2.5], [], []};
config.adaptiveYLimits = {[-2,2], [-2,2], [-1,1], [0,10], [0,10], [-0.06,1.56], [-0.06,1.56]};
config.trackingLogLimits = [1e-5, 10]; % Display only; metrics retain near-zero startup values.
config.fontName = 'Times New Roman';
config.fontSize = 9;
config.lineWidth = 1.05;
config.widthCm = 18.2;
config.trajectoryWidthCm = 8.8;
config.trajectoryDetailHeightCm = 2.35;
config.errorsWidthCm = 8.8;
config.errorsHeightCm = 13.6;
config.inputsWidthCm = 8.8;
config.inputsHeightCm = 10.1;
config.adaptationWidthCm = 8.8;
config.adaptationHeightCm = 10.6;
config.visible = 'off'; % 'on' to open new figures. Never closes existing figures.
config.outputRoot = fullfile(root, 'output');
config.outputFolder = ""; % Empty: new timestamp folder. Explicit path: refresh that output.
config.figureNames = ["case1_trajectories", "case1_errors", ...
    "case1_inputs", "proposed_adaptation"];
end
