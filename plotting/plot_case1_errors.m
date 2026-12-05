function fig = plot_case1_errors(runs, config)
%PLOT_CASE1_ERRORS Compare tracking and containment-target errors by follower.
arguments
    runs (1,3) cell
    config (1,1) struct
end
[fig, layout] = paper_figure(config, 4, 2, config.errorsHeightCm);
fig.Position(3) = config.errorsWidthCm;
handles = gobjects(1,3);
for robot = 1:4
    for column = 1:2
        ax = nexttile(layout);
        hold(ax, 'on');
        for method = 1:3
            r = runs{method}.robots(robot);
            if column == 1
                errorValues = r.trackingError;
            else
                errorValues = r.targetError;
            end
            [t, errorValues] = window_signal(r.time, errorValues, config.window);
            errorNorm = vecnorm(errorValues, 2, 2);
            if column == 1
                errorNorm(errorNorm == 0) = NaN; % True zeros cannot appear on a log axis.
                set(ax, 'YScale', 'log');
            end
            handles(method) = plot(ax, t, errorNorm, 'Color', config.methodColors(method,:), ...
                'LineStyle', config.methodStyles{method}, 'LineWidth', config.lineWidth);
        end
        style_paper_axes(ax, config);
        ax.FontSize = 8;
        xlim(ax, config.window);
        xticks(ax, [config.window(1), mean(config.window), config.window(2)]);
        if column == 1
            ylim(ax, config.trackingLogLimits);
            yticks(ax, [1e-5, 1e-3, 1e-1, 10]);
        elseif ~isempty(config.targetErrorLimits{robot})
            ylim(ax, config.targetErrorLimits{robot});
        end
        if column == 1
            ylabel(ax, sprintf('F%d', robot));
        end
        if robot == 1
            if column == 1
                title(ax, '$\|z_{i1}(t)\|$ (m)', 'Interpreter', 'latex', 'FontSize', 8);
            else
                title(ax, '$\|p_i(t)-\varpi_i(t)\|$ (m)', 'Interpreter', 'latex', 'FontSize', 8);
            end
        end
        if robot == 4
            xlabel(ax, 'Time (s)');
        else
            ax.XTickLabel = [];
        end
    end
end
leg = legend(handles, config.methodNames, 'Orientation', 'vertical', ...
    'FontSize', 8, 'Box', 'off');
leg.Layout.Tile = 'north';
end
