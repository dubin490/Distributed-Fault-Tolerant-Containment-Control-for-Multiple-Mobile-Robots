function [fig, layout] = paper_figure(config, rows, columns, heightCm)
%PAPER_FIGURE Create only a new figure with explicit publication dimensions.
arguments
    config (1,1) struct
    rows (1,1) double
    columns (1,1) double
    heightCm (1,1) double
end
fig = figure('Visible', config.visible, 'Color', 'w', 'Units', 'centimeters', ...
    'Position', [2, 2, config.widthCm, heightCm]);
layout = tiledlayout(fig, rows, columns, 'TileSpacing', 'compact', 'Padding', 'compact');
end
