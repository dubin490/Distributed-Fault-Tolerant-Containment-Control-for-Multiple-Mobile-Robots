function metrics = compute_comparison_metrics(runs, config)
%COMPUTE_COMPARISON_METRICS Integrate original records over common exact windows.
arguments
    runs (1,3) cell
    config (1,1) struct
end
rows = cell(24, 10);
windows = [config.window; config.tailWindow];
index = 0;
for method = 1:3
    for robot = 1:4
        r = runs{method}.robots(robot);
        for k = 1:2
            window = windows(k,:);
            [t, errors] = window_signal(r.time, [r.trackingError, r.targetError], window);
            [tu, u] = window_signal(r.commandTime, r.commands, window);
            duration = diff(window);
            index = index + 1;
            rows(index,:) = {config.methodNames(method), robot, window(1), window(2), ...
                sqrt(trapz(t, sum(errors(:,1:2).^2,2))/duration), ...
                sqrt(trapz(t, sum(errors(:,3:4).^2,2))/duration), ...
                max(abs(u), [], 'all'), sqrt(trapz(tu, sum(u.^2,2))/duration), ...
                max(abs(u(:,1))), max(abs(u(:,2)))};
        end
    end
end
metrics = cell2table(rows, 'VariableNames', {'Method','Follower','Start','Stop', ...
    'TrackingRMS_m','TargetErrorRMS_m','WheelCommandPeak','CombinedCommandRMS', ...
    'RightCommandPeak','LeftCommandPeak'});
end
