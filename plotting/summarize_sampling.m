function summary = summarize_sampling()
%SUMMARIZE_SAMPLING Reproduce the supplemental 0-5 s table from saved data.
% No simulation and no sampling-comparison figure are generated.
root = fileparts(fileparts(mfilename('fullpath')));
names = ["sampling_0p001","sampling_0p006","sampling_0p016"];
periods = [0.001,0.006,0.016];
rows = cell(12,5);
for j = 1:3
    file = fullfile(root,'data',names(j),'recorded_data.mat');
    run = read_comparison_run(file,7,[0 50]);
    for i = 1:4
        r = run.robots(i);
        [t,e] = window_signal(r.time,r.targetError,[0 5]);
        [tu,u] = window_signal(r.commandTime,r.commands,[0 5]);
        rows{(j-1)*4+i,1} = periods(j);
        rows{(j-1)*4+i,2} = i;
        rows{(j-1)*4+i,3} = sqrt(trapz(t,sum(e.^2,2))/5);
        rows{(j-1)*4+i,4} = max(sqrt(trapz(tu,u.^2)/5));
        rows{(j-1)*4+i,5} = max(abs(u),[],'all');
    end
end
metrics = cell2table(rows,'VariableNames',{'SamplingPeriod_s','Follower', ...
    'Transient0to5TargetRMSE_m','MaxWheel0to5RMS_Nm','Wheel0to5Peak_Nm'});
values = zeros(3,4);
for j = 1:3
    selected = metrics.SamplingPeriod_s == periods(j);
    values(j,:) = [periods(j),max(metrics.Transient0to5TargetRMSE_m(selected)), ...
        max(metrics.MaxWheel0to5RMS_Nm(selected)),max(metrics.Wheel0to5Peak_Nm(selected))];
end
summary = array2table(values,'VariableNames',{'SamplingPeriod_s', ...
    'MaxFollower0to5TargetRMSE_m','MaxWheel0to5RMS_Nm','Wheel0to5Peak_Nm'});
folder = fullfile(root,'plotting','output','sampling_comparison');
if ~isfolder(folder), mkdir(folder); end
writetable(metrics,fullfile(folder,'sampling_metrics.csv'));
writetable(summary,fullfile(folder,'sampling_summary.csv'));
disp(summary);
end
