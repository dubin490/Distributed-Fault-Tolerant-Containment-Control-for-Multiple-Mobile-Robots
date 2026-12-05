function run = paper3_plot_run(source)
%PAPER3_PLOT_RUN Read one recorded run; never evaluates a controller or simulates.
% Accepts SimulationOutput, a MAT-file, a saved-run struct, or xout Dataset.
% No input: use current xout and matching workspace logs; ignore stale out.
if nargin<1 || isempty(source)
    if evalin('base','exist(''xout'',''var'')')==1
        source=struct('xout',evalin('base','xout'));
        names={'t','L1','L2','L3','L4'};
        for i=1:4
            names=[names,{sprintf('F%d',i),sprintf('zeta%d',i),...
                sprintf('W%d',i),sprintf('w%d',i),sprintf('F%d_controller',i)}]; %#ok<AGROW>
        end
        for j=1:numel(names)
            if evalin('base',sprintf('exist(''%s'',''var'')',names{j}))==1
                source.(names{j})=evalin('base',names{j});
            end
        end
        fprintf('Using current workspace xout and matching logs (not a possibly older out).\n');
    elseif evalin('base','exist(''out'',''var'')')==1
        source=evalin('base','out');
    else
        error('No recorded run found. Pass out or a saved MAT-file.');
    end
end
if ischar(source) || isstring(source)
    source=load(source);
end
if isstruct(source) && isfield(source,'out') && ~isfield(source,'xout')
    source=source.out;
end
if isa(source,'Simulink.SimulationData.Dataset')
    source=struct('xout',source);
end
if isa(source,'Simulink.SimulationOutput')
    names=source.who;
    saved=struct;
    for j=1:numel(names), saved.(names{j})=source.get(names{j}); end
    source=saved;
end
assert(isstruct(source)&&isfield(source,'xout')&&...
    isa(source.xout,'Simulink.SimulationData.Dataset'),...
    'This run must include xout as a Dataset (model SaveState is enabled).');
rawTime=[];
if isfield(source,'t'), rawTime=source.t(:); end
robots=struct([]);
for i=1:4
    state=findState(source.xout,sprintf('/system_F%d',i));
    if isempty(state), continue; end
    [t,values]=readSignal(state.Values,[]);
    assert(size(values,2)==5,'F%d system state must have five columns.',i);
    name=sprintf('F%d',i);
    if isfield(source,name)
        [loggedTime,loggedValues]=readSignal(source.(name),rawTime);
        assert(isequal(t,loggedTime)&&isequal(values,loggedValues),...
            'F%d and xout differ. Pass data from one simulation run.',i);
    end
    robot=struct('id',i,'time',t,'state',values,'planner',[],...
        'reference',[],'trackingError',[],'plannerError',[],...
        'containmentTargetError',[],'estimateTime',[],'estimates',[],...
        'controllerTime',[],'commands',[],'auxiliaryTime',[],'auxiliaryState',[],...
        'qianDiagnostics',[],'headingFilterState',[],'cmnn',[]);
    planner=findState(source.xout,sprintf('/estimator_F%d',i));
    if ~isempty(planner)
        [pt,pv]=readSignal(planner.Values,[]);
        robot.planner=alignSignal(pt,pv(:,1:2),t);
        robot.trackingError=values(:,1:2)-robot.planner;
    end
    refNames={sprintf('W%d',i),sprintf('w%d',i)};
    for j=1:2
        if isfield(source,refNames{j})
            [rt,rv]=readSignal(source.(refNames{j}),rawTime);
            robot.reference=alignSignal(rt,rv,t);
            robot.containmentTargetError=values(:,1:2)-robot.reference;
            if ~isempty(robot.planner)
                robot.plannerError=robot.planner-robot.reference;
            end
            break
        end
    end
    adaptive=findState(source.xout,sprintf('/controller_F%d',i));
    if ~isempty(adaptive)
        [robot.auxiliaryTime,controllerStates]=readSignal(adaptive.Values,[]);
        assert(ismember(size(controllerStates,2),[1 3 101]),...
            'Qian F%d expects 1/3 nominal states or 101 CMNN states (3 inputs, 7 nodes, 2 wheels).',i);
        % Preserve the existing xi-only plotting interface for both formats.
        robot.auxiliaryState=controllerStates(:,1);
        if size(controllerStates,2)>=3
            % Same timestamps as auxiliaryTime; retain both filter states.
            robot.headingFilterState=controllerStates(:,2:3);
        end
        if size(controllerStates,2)==101
            % Decode the recorded layout, not today's controller parameters.
            % Never interpret CMNN weights as this paper's physical estimates.
            sampleCount=size(controllerStates,1);
            robot.cmnn=struct('time',robot.auxiliaryTime, ...
                'weights',reshape(controllerStates(:,4:17),sampleCount,7,2), ...
                'centers',reshape(controllerStates(:,18:59),sampleCount,3,7,2), ...
                'widths',reshape(controllerStates(:,60:101),sampleCount,3,7,2), ...
                'layoutVersion','qian-cmnn-3x7x2-v1');
        end
    end
    name=sprintf('F%d_controller',i);
    if isfield(source,name)
        [ct,cv]=readSignal(source.(name),rawTime);
        assert(size(cv,2)>=2,'F%d controller log must contain both wheel commands.',i);
        assert(abs(ct(1)-t(1))<1e-8&&abs(ct(end)-t(end))<1e-8,...
            'F%d controller log time range differs from its state record.',i);
        robot.controllerTime=ct; robot.commands=cv(:,1:2);
        if size(cv,2)==9, robot.qianDiagnostics=cv(:,5:9); end
    end
    if isempty(robots), robots=robot; else, robots(end+1)=robot; end %#ok<AGROW>
end
assert(~isempty(robots),'No system_F1--system_F4 state records in this run.');
run=struct('robots',robots,'leaderTime',[],'leaders',{{}});
for i=1:4
    name=sprintf('L%d',i);
    if ~isfield(source,name), break; end
    [lt,lv]=readSignal(source.(name),rawTime);
    if i==1, run.leaderTime=lt; end
    run.leaders{i}=alignSignal(lt,lv,run.leaderTime);
end
fprintf('Detected recorded followers: %s. No simulation started.\n',mat2str([robots.id]));
end

function state=findState(dataset,suffix)
state=[];
for j=1:dataset.numElements
    entry=dataset.get(j);
    if endsWith(entry.BlockPath.getBlock(entry.BlockPath.getLength),suffix)
        assert(isempty(state),'Multiple state records match %s.',suffix);
        state=entry;
    end
end
end

function [t,v]=readSignal(value,fallbackTime)
if isa(value,'timeseries')
    t=value.Time(:);v=value.Data;
elseif isstruct(value)&&isfield(value,'time')&&isfield(value,'signals')
    t=value.time(:);v=[];
    for j=1:numel(value.signals), v=[v,value.signals(j).values]; end %#ok<AGROW>
elseif isnumeric(value)
    t=fallbackTime;v=value;
else
    error('Unsupported log format; use timeseries, Structure With Time, or Array.');
end
assert(~isempty(t)&&numel(t)>1&&ismatrix(v)&&size(v,1)==numel(t),...
    'Log needs a matching time vector and one row per sample.');
assert(all(isfinite(t))&&all(isfinite(v),'all')&&all(diff(t)>=0),...
    'Logs must have finite data and nondecreasing time.');
[t,keep]=unique(t,'last');v=v(keep,:);
assert(numel(t)>1,'At least two distinct recorded times are required.');
end

function values=alignSignal(t,values,target)
assert(target(1)>=t(1)-1e-9&&target(end)<=t(end)+1e-9,...
    'Recorded signal does not cover the selected state time range.');
if ~isequal(t,target)
    values=interp1(t,values,min(max(target,t(1)),t(end)),'linear');
end
end
