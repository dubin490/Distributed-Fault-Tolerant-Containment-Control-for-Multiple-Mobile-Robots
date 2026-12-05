function fig = plot_proposed_adaptation(run, config)
%PLOT_PROPOSED_ADAPTATION Plot the seven recorded estimates, not CMNN states.
arguments
    run (1,1) struct
    config (1,1) struct
end
[fig, layout] = paper_figure(config, 4, 2, config.adaptationHeightCm);
fig.Position(3) = config.adaptationWidthCm;
delete(layout);
labels = {'$\hat a_{iv}$','$\hat a_{iw}$','$\hat c_i$', ...
    '$\hat\rho_{i1}$','$\hat\rho_{i4}$','$\hat m_{i2}$','$\hat m_{i3}$'};
handles = gobjects(1,4);
parameterOrder = [1, 2, 4, 5, 6, 7, 3];
for panel = 1:7
    parameter = parameterOrder(panel);
    row = floor((panel-1)/2);
    column = mod(panel-1,2);
    ax = axes(fig, 'Position', [0.14+0.50*column, 0.10+(3-row)*0.23, 0.33, 0.16]);
    hold(ax, 'on');
    for robot = 1:4
        r = run.robots(robot);
        assert(size(r.estimates,2) == 7, 'Expected seven proposed-controller estimates.');
        [t, values] = window_signal(r.estimateTime, r.estimates(:,parameter), config.window);
        handles(robot) = plot(ax, t, values, 'Color', config.robotColors(robot,:), ...
            'LineStyle', config.robotStyles{robot}, 'LineWidth', config.lineWidth);
    end
    style_paper_axes(ax, config);
    ax.FontSize = 8;
    ylabel(ax, labels{parameter}, 'Interpreter', 'latex');
    xlim(ax, config.window);
    xticks(ax, [config.window(1), mean(config.window), config.window(2)]);
    if isempty(config.adaptiveYLimits{parameter})
        limits = ylim(ax);
        ylim(ax, limits + [-1,1]*0.04*diff(limits));
    else
        ylim(ax, config.adaptiveYLimits{parameter});
    end
    if parameter <= 5
        limits = config.adaptiveYLimits{parameter};
        yticks(ax, [limits(1), mean(limits), limits(2)]);
    else
        yticks(ax, [0, 1.5]);
    end
    if panel == 6 || panel == 7
        xlabel(ax, 'Time (s)');
    else
        ax.XTickLabel = [];
    end
end
leg = legend(handles, config.robotNames, 'FontSize', 8, ...
    'Orientation', 'vertical', 'Box', 'off');
leg.Units = 'normalized';
leg.Position = [0.67, 0.105, 0.26, 0.15];
end
