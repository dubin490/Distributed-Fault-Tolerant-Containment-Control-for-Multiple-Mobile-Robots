function fig = plot_case1_trajectories(runs, config)
%PLOT_CASE1_TRAJECTORIES Full paths with proposed-method history snapshots.
arguments
    runs (1,3) cell
    config (1,1) struct
end
fullBounds = [Inf, -Inf, Inf, -Inf];
detailBounds = repmat(fullBounds, 2, 1);
for method = 1:3
    for robot = 1:4
        r = runs{method}.robots(robot);
        [~, points] = window_signal(r.time, r.state(:,1:2), config.window);
        fullBounds = includeBounds(fullBounds, points);
        if method == 1
            for detail = 1:2
                [~, history] = window_signal(r.time, r.state(:,1:2), ...
                    [config.window(1), config.detailSnapshotTimes(detail)]);
                detailBounds(detail,:) = includeBounds(detailBounds(detail,:), history);
            end
        end
        [~, points] = window_signal(runs{method}.leaderTime, runs{method}.leaders{robot}, config.window);
        fullBounds = includeBounds(fullBounds, points);
        if method == 1
            for detail = 1:2
                [~, history] = window_signal(runs{method}.leaderTime, ...
                    runs{method}.leaders{robot}, [config.window(1), config.detailSnapshotTimes(detail)]);
                detailBounds(detail,:) = includeBounds(detailBounds(detail,:), history);
            end
        end
    end
end
fullBounds = paddedBounds(fullBounds, 0.06);
for detail = 1:2
    detailBounds(detail,:) = paddedBounds(detailBounds(detail,:), 0.06);
end
% Match axes sizes to spatial extents: equal geometry without blank side bands.
mainLeft = 0.95;
mainWidth = config.trajectoryWidthCm-mainLeft-0.30;
mainHeight = mainWidth*diff(fullBounds(3:4))/diff(fullBounds(1:2));
detailHeight = config.trajectoryDetailHeightCm;
detailWidths = detailHeight*(detailBounds(:,2)-detailBounds(:,1)) ...
    ./ (detailBounds(:,4)-detailBounds(:,3));
detailGap = 0.75;
detailLeft = mainLeft+(mainWidth-sum(detailWidths)-detailGap)/2;
mainBottoms(3) = 0.65;
mainBottoms(2) = mainBottoms(3)+mainHeight+0.90;
detailBottom = mainBottoms(2)+mainHeight+0.80;
mainBottoms(1) = detailBottom+detailHeight+0.90;
figureHeight = mainBottoms(1)+mainHeight+0.95;
fig = figure('Visible', config.visible, 'Color', 'w', 'Units', 'centimeters', ...
    'Position', [2, 2, config.trajectoryWidthCm, figureHeight]);
handles = gobjects(1,4);
for method = 1:3
    run = runs{method};
    for column = 1:(1+2*(method==1))
        if column == 1
            position = [mainLeft, mainBottoms(method), mainWidth, mainHeight];
        else
            position = [detailLeft+(column-2)*(detailWidths(1)+detailGap), ...
                detailBottom, detailWidths(column-1), detailHeight];
        end
        ax = axes(fig, 'Units', 'centimeters', 'Position', position);
        hold(ax, 'on');
        if column == 1
            for leader = 1:4
                [~, points] = window_signal(run.leaderTime, run.leaders{leader}, config.window);
                plot(ax, points(:,1), points(:,2), '-', 'Color', [0.8,0.8,0.8], 'LineWidth', 0.5);
            end
            for instant = config.snapshotTimes
                drawHull(ax, run, instant);
                point = interp1(run.leaderTime, run.leaders{1}, instant);
                text(ax, point(1), point(2)+0.22, sprintf('%g s', instant), ...
                    'FontName', config.fontName, 'FontSize', 7, ...
                    'HorizontalAlignment', 'center', 'Color', [0.35,0.35,0.35]);
            end
        else
            instant = config.detailSnapshotTimes(column-1);
            for leader = 1:4
                [~, points] = window_signal(run.leaderTime, run.leaders{leader}, ...
                    [config.window(1), instant]);
                plot(ax, points(:,1), points(:,2), '-', 'Color', [0.8,0.8,0.8], 'LineWidth', 0.5);
            end
            drawHull(ax, run, instant);
        end
        for robot = 1:4
            r = run.robots(robot);
            color = config.robotColors(robot,:);
            if column == 1
                [~, p] = window_signal(r.time, r.state(:,1:2), config.window);
                handles(robot) = plot(ax, p(:,1), p(:,2), 'Color', color, ...
                    'LineStyle', config.robotStyles{robot}, 'LineWidth', config.lineWidth);
                for instant = config.snapshotTimes
                    state = interp1(r.time, r.state, instant);
                    drawVehicle(ax, state, color);
                end
            else
                instant = config.detailSnapshotTimes(column-1);
                [~, p] = window_signal(r.time, r.state(:,1:2), [config.window(1), instant]);
                plot(ax, p(:,1), p(:,2), 'Color', color, ...
                    'LineStyle', config.robotStyles{robot}, 'LineWidth', config.lineWidth);
                plot(ax, p(1,1), p(1,2), 'o', 'MarkerSize', 3, ...
                    'MarkerEdgeColor', color, 'MarkerFaceColor', 'w');
                state = interp1(r.time, r.state, instant);
                drawVehicle(ax, state, color);
            end
        end
        style_paper_axes(ax, config);
        ax.FontSize = 7.5;
        axis(ax, 'equal');
        if column == 1
            axis(ax, fullBounds);
        else
            axis(ax, detailBounds(column-1,:));
        end
        if column == 1
            if method ~= 2
                xlabel(ax, '$x$ (m)', 'Interpreter', 'latex');
            end
            ylabel(ax, '$y$ (m)', 'Interpreter', 'latex');
            title(ax, config.methodNames(method), 'FontWeight', 'normal');
        else
            text(ax, 0.025, 0.95, sprintf('t = %g s', config.detailSnapshotTimes(column-1)), ...
                'Units', 'normalized', 'VerticalAlignment', 'top', ...
                'FontName', config.fontName, 'FontSize', 7.5, ...
                'BackgroundColor', 'white', 'Margin', 1);
        end
    end
end
leaderHandle = plot(ax, NaN, NaN, 's', 'MarkerSize', 3.2, ...
    'MarkerEdgeColor', [0.4,0.4,0.4], 'MarkerFaceColor', 'w', 'LineStyle', 'none');
leg = legend([handles, leaderHandle], [config.robotNames, "Leader"], 'Orientation', 'horizontal', ...
    'FontSize', 8, 'Box', 'off');
leg.ItemTokenSize = [12, 8];
leg.Units = 'centimeters';
leg.Position = [mainLeft, figureHeight-0.35, mainWidth, 0.30];
end

function bounds = includeBounds(bounds, points)
bounds = [min(bounds(1), min(points(:,1))), max(bounds(2), max(points(:,1))), ...
    min(bounds(3), min(points(:,2))), max(bounds(4), max(points(:,2)))];
end

function bounds = paddedBounds(bounds, fraction)
dx = max(bounds(2)-bounds(1), 1)*fraction;
dy = max(bounds(4)-bounds(3), 1)*fraction;
bounds = bounds + [-dx, dx, -dy, dy];
end

function drawHull(ax, run, instant)
points = zeros(4,2);
for leader = 1:4
    points(leader,:) = interp1(run.leaderTime, run.leaders{leader}, instant);
end
index = convhull(points(:,1), points(:,2));
plot(ax, points(index,1), points(index,2), '-', 'Color', [0.55,0.55,0.55], 'LineWidth', 0.7);
plot(ax, points(:,1), points(:,2), 's', 'MarkerSize', 3.2, ...
    'MarkerEdgeColor', [0.4,0.4,0.4], 'MarkerFaceColor', 'w', 'LineStyle', 'none');
end

function drawVehicle(ax, state, color)
% Stylized small tracked vehicle. Its marked point is exactly the recorded p_i.
rotation = [cos(state(3)), -sin(state(3)); sin(state(3)), cos(state(3))];
body = [-0.20,-0.065; 0.06,-0.065; 0.06,0.065; -0.20,0.065];
patchShape(ax, body, rotation, state(1:2), color);
for side = [-1,1]
    track = [-0.22,side*0.075; 0.075,side*0.075; 0.075,side*0.115; -0.22,side*0.115];
    patchShape(ax, track, rotation, state(1:2), [0.25,0.25,0.25]);
end
barrel = [-0.045,0; 0.11,0]*rotation' + state(1:2);
plot(ax, barrel(:,1), barrel(:,2), '-', 'Color', color, 'LineWidth', 1.3);
plot(ax, state(1), state(2), '.', 'Color', 'w', 'MarkerSize', 2);
end

function patchShape(ax, vertices, rotation, position, color)
points = vertices*rotation' + position;
patch(ax, points(:,1), points(:,2), color, 'EdgeColor', [0.2,0.2,0.2], 'LineWidth', 0.35);
end
