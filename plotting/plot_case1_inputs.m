function fig = plot_case1_inputs(runs, config, window)
%PLOT_CASE1_INPUTS Retain signed wheel commands; rows identify controllers.
arguments
    runs (1,3) cell
    config (1,1) struct
    window (1,2) double
end
[fig, layout] = paper_figure(config, 3, 2, config.inputsHeightCm);
fig.Position(3) = config.inputsWidthCm;
handles = gobjects(1,4);
mainAxes = gobjects(3,2);
for method = 1:3
    axesRow = gobjects(1,2);
    magnitude = 0;
    for wheel = 1:2
        ax = nexttile(layout);
        axesRow(wheel) = ax;
        mainAxes(method,wheel) = ax;
        hold(ax, 'on');
        for robot = 1:4
            r = runs{method}.robots(robot);
            [t, u] = window_signal(r.commandTime, r.commands(:,wheel), window);
            magnitude = max(magnitude, max(abs(u)));
            handles(robot) = plot(ax, t, u, 'Color', config.robotColors(robot,:), ...
                'LineStyle', config.robotStyles{robot}, 'LineWidth', config.lineWidth);
        end
        style_paper_axes(ax, config);
        ax.FontSize = 8;
        xlim(ax, window);
        xticks(ax, [window(1), mean(window), window(2)]);
        if wheel == 1
            ylabel(ax, config.methodNames(method), 'FontSize', 7.5);
        end
        if method == 1
            if wheel == 1
                title(ax, '$u_{ir}$ (N m)', 'Interpreter', 'latex');
            else
                title(ax, '$u_{il}$ (N m)', 'Interpreter', 'latex');
            end
        end
        if method == 3
            xlabel(ax, 'Time (s)');
        else
            ax.XTickLabel = [];
        end
    end
    for wheel = 1:2
        ylim(axesRow(wheel), max(magnitude,eps)*[-1.08, 1.08]);
    end
end
leg = legend(handles, config.robotNames, 'Orientation', 'horizontal', ...
    'FontSize', 8, 'Box', 'off');
leg.Layout.Tile = 'north';
drawnow;
% The insets occupy the upper blank regions away from the startup spike.
% Their axes retain all recorded points in the indicated time windows.
for method = 1:2
    for wheel = 1:2
        parent = mainAxes(method,wheel);
        parent.Units = 'normalized';
        position = parent.Position;
        addInset(fig, runs{method}, config, wheel, config.inputStartWindow, ...
            position, 0.62, sprintf('%g-%g s', config.inputStartWindow));
    end
end
end

function addInset(fig, run, config, wheel, window, parentPosition, yOffset, label)
position = [parentPosition(1)+0.26*parentPosition(3), ...
    parentPosition(2)+yOffset*parentPosition(4), ...
    0.69*parentPosition(3), 0.29*parentPosition(4)];
ax = axes(fig, 'Units', 'normalized', 'Position', position, 'Color', 'white');
hold(ax, 'on');
minimum = Inf;
maximum = -Inf;
for robot = 1:4
    r = run.robots(robot);
    [t, u] = window_signal(r.commandTime, r.commands(:,wheel), window);
    minimum = min(minimum, min(u));
    maximum = max(maximum, max(u));
    plot(ax, t, u, 'Color', config.robotColors(robot,:), ...
        'LineStyle', config.robotStyles{robot}, 'LineWidth', 0.75);
end
style_paper_axes(ax, config);
set(ax, 'FontSize', 6, 'LineWidth', 0.5, 'TickDir', 'in');
xlim(ax, window);
xticks(ax, window);
margin = max(maximum-minimum, eps)*0.09;
ylim(ax, [minimum-margin, maximum+margin]);
title(ax, label, 'FontName', config.fontName, 'FontSize', 6, 'FontWeight', 'normal');
end
