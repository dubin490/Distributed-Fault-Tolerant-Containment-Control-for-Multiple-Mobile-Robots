function run = read_comparison_run(file, expectedStates, window)
%READ_COMPARISON_RUN Decode explicit archives, never the base workspace.
arguments
    file (1,1) string {mustBeFile}
    expectedStates (1,1) double {mustBeMember(expectedStates, [7, 3, 101])}
    window (1,2) double
end
loaded = load(file, 'source');
assert(isfield(loaded, 'source'), 'Archive must contain source: %s', file);
source = loaded.source;
if isa(source, 'Simulink.SimulationOutput')
    names = source.who;
    converted = struct;
    for k = 1:numel(names)
        converted.(names{k}) = source.get(names{k});
    end
    source = converted;
end
assert(isstruct(source) && isfield(source, 'xout') && isfield(source, 't'), ...
    'Archive must contain xout and t.');
for robot = 1:4
    [t, p] = stateSignal(source.xout, sprintf('/system_F%d', robot));
    assert(size(p,2) == 5, 'Expected five physical states.');
    assert(t(1) <= window(1) && t(end) >= window(2), 'Incomplete physical time range.');
    [loggedTime, loggedState] = readLog(source.(sprintf('F%d', robot)), source.t(:));
    assert(isequal(t, loggedTime) && isequal(p, loggedState), ...
        'F%d and xout do not belong to the same run.', robot);
    [tz, z] = stateSignal(source.xout, sprintf('/estimator_F%d', robot));
    assert(size(z,2) >= 2, 'Planner must contain its two position states.');
    planner = alignSignal(tz, z(:,1:2), t);
    name = sprintf('W%d', robot);
    if ~isfield(source, name)
        name = sprintf('w%d', robot);
    end
    [tw, w] = readLog(source.(name), source.t(:));
    assert(size(w,2) == 2, 'Containment target must have two coordinates.');
    target = alignSignal(tw, w, t);
    [tc, controller] = stateSignal(source.xout, sprintf('/controller_F%d', robot));
    assert(size(controller,2) == expectedStates, 'Unexpected F%d controller state layout.', robot);
    [tu, u] = readLog(source.(sprintf('F%d_controller', robot)), source.t(:));
    assert(size(u,2) >= 2 && tu(1) <= window(1) && tu(end) >= window(2), ...
        'Missing full-range left/right command record.');
    entry = struct('time', t, 'state', p, 'planner', planner, 'target', target, ...
        'trackingError', p(:,1:2)-planner, 'targetError', p(:,1:2)-target, ...
        'commandTime', tu, 'commands', u(:,1:2), 'estimateTime', tc, 'estimates', []);
    if expectedStates == 7
        entry.estimates = controller;
    end
    if robot == 1
        robots = repmat(entry, 1, 4);
    end
    robots(robot) = entry;
end
leaders = cell(1, 4);
for robot = 1:4
    [lt, lp] = readLog(source.(sprintf('L%d', robot)), source.t(:));
    assert(size(lp,2) == 2, 'Leader log must contain x and y.');
    if robot == 1
        leaderTime = lt;
    end
    leaders{robot} = alignSignal(lt, lp, leaderTime);
end
assert(leaderTime(1) <= window(1) && leaderTime(end) >= window(2), 'Incomplete leader record.');
run = struct('robots', robots, 'leaders', {leaders}, 'leaderTime', leaderTime, 'file', file);
end

function [t, values] = stateSignal(dataset, suffix)
found = false;
for k = 1:dataset.numElements
    element = dataset.get(k);
    if endsWith(element.BlockPath.getBlock(element.BlockPath.getLength), suffix)
        assert(~found, 'Duplicate state for %s.', suffix);
        found = true;
        [t, values] = readLog(element.Values, []);
    end
end
assert(found, 'Missing state %s.', suffix);
end

function [t, values] = readLog(signal, fallback)
if isa(signal, 'timeseries')
    t = signal.Time(:);
    values = signal.Data;
elseif isstruct(signal) && isfield(signal, 'signals')
    t = signal.time(:);
    parts = arrayfun(@(s) s.values, signal.signals, 'UniformOutput', false);
    values = horzcat(parts{:});
elseif isnumeric(signal)
    t = fallback;
    values = signal;
else
    error('paperfig:LogFormat', 'Unsupported saved signal format.');
end
assert(ismatrix(values) && size(values,1) == numel(t) && numel(t) > 1, 'Invalid signal dimensions.');
assert(all(isfinite(values), 'all') && all(isfinite(t)) && all(diff(t) >= 0), ...
    'Signal must have finite values and nondecreasing time.');
[t, indices] = unique(t, 'last');
values = values(indices,:);
end

function values = alignSignal(t, values, target)
assert(target(1) >= t(1) && target(end) <= t(end), 'Alignment would extrapolate.');
if ~isequal(t, target)
    values = interp1(t, values, target, 'linear');
end
end
