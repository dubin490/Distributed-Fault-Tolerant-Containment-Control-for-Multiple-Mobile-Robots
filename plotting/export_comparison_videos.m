function files = export_comparison_videos(opts)
%EXPORT_COMPARISON_VIDEOS Export recorded trajectories, not live simulation.
% Run run_trajectory_videos, or:
% export_comparison_videos(FrameRate=25, Speed=1)
% All methods share fixed axes, vehicle scale, duration and frame times.
arguments
    opts.FrameRate (1,1) double {mustBePositive,mustBeFinite} = 25
    opts.Speed (1,1) double {mustBePositive,mustBeFinite} = 1
    opts.OutputDirectory (1,1) string = ""
    opts.Window (1,2) double = [0 50]
    opts.Methods (1,:) double {mustBeMember(opts.Methods,[1 2 3])} = [1 2 3]
    opts.PreviewOnly (1,1) logical = false
end
config = figure_config();
assert(opts.Window(2)>opts.Window(1),'Video interval must increase.');
if opts.OutputDirectory == ""
    opts.OutputDirectory = fullfile(fileparts(mfilename('fullpath')), ...
        'output','trajectory_videos');
end
if ~isfolder(opts.OutputDirectory), mkdir(opts.OutputDirectory); end
names = ["proposed_trajectories","qian_ftc_trajectories","qian_nominal_trajectories"];
files = fullfile(opts.OutputDirectory,names+".mp4");
runs = cell(1,3);
bounds = [inf -inf inf -inf];
errorMaximum = 0;
for method = 1:3
    runs{method} = read_comparison_run(config.runFiles(method), ...
        config.stateCounts(method),opts.Window);
    for i = 1:4
        r = runs{method}.robots(i);
        keep = r.time>=opts.Window(1) & r.time<=opts.Window(2);
        bounds = growBounds(bounds,r.state(keep,1:2));
        errorMaximum = max(errorMaximum,max(vecnorm(r.targetError(keep,:),2,2)));
        keep = runs{method}.leaderTime>=opts.Window(1) & ...
            runs{method}.leaderTime<=opts.Window(2);
        bounds = growBounds(bounds,runs{method}.leaders{i}(keep,1:2));
    end
end
span = [bounds(2)-bounds(1),bounds(4)-bounds(3)];
bounds = bounds + [-.04 .04 -.08 .08].*span([1 1 2 2]);
glyphSize = .017*max(span);
nFrames = ceil(diff(opts.Window)/opts.Speed*opts.FrameRate)+1;
frameTimes = linspace(opts.Window(1),opts.Window(2),nFrames)';
for method = opts.Methods
    fprintf('Exporting %s: %d frames\n',config.methodNames(method),nFrames);
    exportOne(runs{method},config,method,files(method),frameTimes, ...
        bounds,glyphSize,opts.FrameRate,errorMaximum,opts.PreviewOnly);
end
if opts.PreviewOnly, return; end
widths = zeros(3,1); heights = widths;
for method = 1:3
    v = VideoReader(files(method));
    assert(abs(v.Duration-nFrames/opts.FrameRate)<2/opts.FrameRate, ...
        'Missing or incomplete video: %s',files(method));
    widths(method)=v.Width; heights(method)=v.Height;
end
assert(all(widths==widths(1)) && all(heights==heights(1)), ...
    'Video dimensions differ between methods.');
manifest = table(config.methodNames(:),config.runFiles(:),files(:), ...
    repmat(opts.Window(1),3,1),repmat(opts.Window(2),3,1), ...
    repmat(opts.FrameRate,3,1),repmat(opts.Speed,3,1), ...
    repmat(nFrames,3,1),'VariableNames', ...
    {'Method','Source','Video','StartTime','EndTime','FrameRate','Speed','FrameCount'});
manifest.Width=widths; manifest.Height=heights;
writetable(manifest,fullfile(opts.OutputDirectory,'video_sources.csv'));
fprintf('Finished all three trajectory videos.\n');
end

function exportOne(run,config,method,file,frameTimes,bounds,glyphSize,fps,errorMaximum,previewOnly)
% Uniform frame times avoid dropped simulation intervals from UI delays.
poses = cell(1,4); leaderPoses = zeros(numel(frameTimes),2,4);
histories = cell(1,4); historyTimes = cell(1,4);
for i = 1:4
    r = run.robots(i); state = r.state(:,1:3);
    state(:,3) = unwrap(state(:,3));
    poses{i} = interp1(r.time,state,frameTimes,'linear');
    leaderPoses(:,:,i) = interp1(run.leaderTime,run.leaders{i}(:,1:2),frameTimes,'linear');
    keep = r.time>=frameTimes(1) & r.time<=frameTimes(end);
    histories{i} = r.state(keep,1:2); historyTimes{i} = r.time(keep);
end
fig = figure('Color','w','Visible','off','Units','pixels', ...
    'Position',[30 30 1600 800],'MenuBar','none','ToolBar','none', ...
    'NumberTitle','off','Name',config.methodNames(method),'Resize','off');
cleanupFigure = onCleanup(@() close(fig)); %#ok<NASGU>
ax = axes(fig,'Position',[.045 .16 .59 .68]);
hold(ax,'on'); axis(ax,'equal'); axis(ax,bounds); box(ax,'on');
set(ax,'FontName','Times New Roman','FontSize',15,'LineWidth',1, ...
    'TickDir','out','Layer','top');
xlabel(ax,'x (m)'); ylabel(ax,'y (m)');
hull = patch(ax,nan,nan,[.87 .90 .94],'FaceAlpha',.16, ...
    'EdgeColor',[.35 .40 .46],'LineWidth',1.3);
trails = gobjects(1,4); vehicles = gobjects(1,4);
for i = 1:4
    trails(i) = plot(ax,nan,nan,'Color',config.robotColors(i,:), ...
        'LineStyle',config.robotStyles{i},'LineWidth',1.6);
    plot(ax,poses{i}(1,1),poses{i}(1,2),'o','MarkerSize',4, ...
        'MarkerEdgeColor',config.robotColors(i,:),'MarkerFaceColor','w');
    vehicles(i) = drawRobot(ax,poses{i}(1,:),config.robotColors(i,:),glyphSize);
end
leader = plot(ax,nan,nan,'s','MarkerSize',7,'MarkerFaceColor','w', ...
    'MarkerEdgeColor',[.15 .15 .15],'LineStyle','none','LineWidth',1);
legend(ax,[trails leader],[config.robotNames "Leader"], ...
    'Location','northoutside','Orientation','horizontal','Box','off','FontSize',15);
clockText = text(ax,.015,.96,'','Units','normalized','VerticalAlignment','top', ...
    'FontName','Times New Roman','FontSize',16,'BackgroundColor','w','Margin',3);
annotation(fig,'textbox',[.12 .935 .76 .05],'String',config.methodNames(method), ...
    'EdgeColor','none','HorizontalAlignment','center','FontName','Times New Roman', ...
    'FontSize',20,'FontWeight','bold');
panelAxes=gobjects(1,3); curves=gobjects(3,4); cursors=gobjects(1,3);
signalTimes=cell(3,4); signalValues=cell(3,4);
bottoms=[.71 .41 .11];
panelTitles={'Right-wheel commands','Left-wheel commands','Containment-target error'};
panelLabels={'$u_{ir}$ (N m)','$u_{il}$ (N m)','$\|p_i-\varpi_i\|$ (m)'};
for panel=1:3
    panelAxes(panel)=axes(fig,'Position',[.735 bottoms(panel) .245 .18]);
    hold(panelAxes(panel),'on'); box(panelAxes(panel),'on');
    set(panelAxes(panel),'FontName','Times New Roman','FontSize',12, ...
        'LineWidth',.8,'XLim',[frameTimes(1) frameTimes(end)],'TickDir','out');
    title(panelAxes(panel),panelTitles{panel},'FontWeight','normal','FontSize',14);
    ylabel(panelAxes(panel),panelLabels{panel},'Interpreter','latex');
    xlabel(panelAxes(panel),'t (s)');
    lo=0; hi=0;
    for i=1:4
        r=run.robots(i);
        if panel<3
            times=r.commandTime; values=r.commands(:,panel);
        else
            times=r.time; values=vecnorm(r.targetError,2,2);
        end
        keep=times>=frameTimes(1) & times<=frameTimes(end);
        signalTimes{panel,i}=times(keep); signalValues{panel,i}=values(keep);
        lo=min(lo,min(values(keep))); hi=max(hi,max(values(keep)));
        curves(panel,i)=plot(panelAxes(panel),nan,nan, ...
            'Color',config.robotColors(i,:),'LineStyle',config.robotStyles{i},'LineWidth',1.1);
    end
    if panel==3
        ylim(panelAxes(panel),[0 max(.1,1.08*errorMaximum)]);
    else
        padding=.08*max(hi-lo,1); ylim(panelAxes(panel),[lo-padding hi+padding]);
    end
    cursors(panel)=xline(panelAxes(panel),frameTimes(1),':','Color',[.45 .45 .45]);
end
% Fixed full-run torque limits preserve startup peaks. Error limits are shared
% by all methods; no clipping, smoothing, or interpolation-only resampling.
if previewOnly
    frameIndices=round(numel(frameTimes)/2);
else
    frameIndices=1:numel(frameTimes);
end
if ~previewOnly
videoPath=replace(file,'.mp4','.partial.mp4');
writer = VideoWriter(videoPath,'MPEG-4'); writer.FrameRate = fps; writer.Quality = 95;
open(writer); cleanupVideo = onCleanup(@() close(writer));
end
for k = frameIndices
    for i = 1:4
        setRobotPose(vehicles(i),poses{i}(k,:));
        keep = historyTimes{i}<frameTimes(k);
        set(trails(i),'XData',[histories{i}(keep,1);poses{i}(k,1)], ...
            'YData',[histories{i}(keep,2);poses{i}(k,2)]);
    end
    lp = reshape(leaderPoses(k,:,:),2,4)';
    index = convhull(lp(:,1),lp(:,2));
    set(hull,'XData',lp(index,1),'YData',lp(index,2));
    set(leader,'XData',lp(:,1),'YData',lp(:,2));
    clockText.String = sprintf('t = %.2f s',frameTimes(k));
    for panel=1:3
        cursors(panel).Value=frameTimes(k);
        for i=1:4
            times=signalTimes{panel,i}; values=signalValues{panel,i};
            keep=times<frameTimes(k);
            valueNow=interp1(times,values,frameTimes(k),'linear');
            set(curves(panel,i),'XData',[times(keep);frameTimes(k)], ...
                'YData',[values(keep);valueNow]);
        end
    end
    drawnow;
    frame = getframe(fig);
    if previewOnly
        imwrite(frame.cdata,file+".preview.png");
    else
        writeVideo(writer,frame);
    end
    if mod(k,250)==0 || k==numel(frameTimes)
        fprintf('%s: %d/%d frames (t=%.2f s)\n',config.methodNames(method),k,numel(frameTimes),frameTimes(k));
        statusFile=fopen(fullfile(fileparts(file),'export_progress.txt'),'w');
        if statusFile>=0
            fprintf(statusFile,'%s: %d/%d frames (t=%.2f s)\n', ...
                config.methodNames(method),k,numel(frameTimes),frameTimes(k));
            fclose(statusFile);
        end
    end
end
if previewOnly, return; end
clear cleanupVideo
v = VideoReader(videoPath);
% getframe uses physical pixels, including the Windows display scaling.
assert(v.Width==size(frame.cdata,2) && v.Height==size(frame.cdata,1), ...
    'Video dimensions do not match the captured frames.');
assert(abs(v.Duration-numel(frameTimes)/fps)<2/fps,'Incomplete exported video.');
fprintf('Verified %s: %.3f s, %dx%d\n',file,v.Duration,v.Width,v.Height);
clear v
movefile(videoPath,file,'f');
end

function bounds = growBounds(bounds,p)
bounds = [min(bounds(1),min(p(:,1))),max(bounds(2),max(p(:,1))), ...
    min(bounds(3),min(p(:,2))),max(bounds(4),max(p(:,2)))];
end

function h=drawRobot(ax,state,c,sz)
% Schematic tracked tank; p_i is at 65% of hull length from rear to front.
% Hull spans [-1.3,0.7]. Barrel is decorative and does not move the anchor.
tankScale=0.54; % 10% smaller than 0.6; position anchor is unchanged.
 sz=sz*tankScale;
h=hgtransform('Parent',ax);
for side=[-1 1]
    patch('Parent',h,'XData',sz*[-1.35 -1.23 .53 .68 .68 .53 -1.23 -1.35], ...
        'YData',sz*side*[.53 .44 .44 .53 .77 .86 .86 .77], ...
        'FaceColor',[.16 .18 .20],'EdgeColor',[.08 .09 .10],'LineWidth',.6);
    for treadX=linspace(-1.18,.5,8)
        line('Parent',h,'XData',sz*[treadX treadX], ...
            'YData',sz*side*[.49 .81],'Color',[.48 .50 .52],'LineWidth',.5);
    end
end
patch('Parent',h,'XData',sz*[-1.3 .46 .7 .7 .46 -1.3], ...
    'YData',sz*[-.52 -.52 -.32 .32 .52 .52], ...
    'FaceColor',c,'EdgeColor',c*.5,'LineWidth',.7);
% Forward barrel and circular turret; neither represents an extra state.
patch('Parent',h,'XData',sz*[-.3 1.05 1.05 -.3], ...
    'YData',sz*[-.075 -.075 .075 .075], ...
    'FaceColor',c*.65,'EdgeColor',c*.4,'LineWidth',.5);
turretAngle=linspace(0,2*pi,25);
patch('Parent',h,'XData',sz*(-.38+.38*cos(turretAngle)), ...
    'YData',sz*.34*sin(turretAngle),'FaceColor',.7*c+.3, ...
    'EdgeColor',c*.45,'LineWidth',.6);
line('Parent',h,'XData',0,'YData',0,'LineStyle','none', ...
    'Marker','o','MarkerSize',2,'MarkerFaceColor','w','MarkerEdgeColor',c*.4);
setRobotPose(h,state);
end

function setRobotPose(h,state)
% Translation maps local [0,0] exactly to the recorded position.
h.Matrix=[cos(state(3)) -sin(state(3)) 0 state(1); ...
    sin(state(3)) cos(state(3)) 0 state(2);0 0 1 0;0 0 0 1];
end

