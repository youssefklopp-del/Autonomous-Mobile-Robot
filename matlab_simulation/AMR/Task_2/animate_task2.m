function fig = animate_task2(T, playbackSpeed, videoFile)
% Replay measured trajectory with a chase view, optical view and course map.
addpath(fileparts(fileparts(mfilename('fullpath'))));
if nargin < 2, playbackSpeed = 1; end
validateattributes(playbackSpeed,{'numeric'},{'scalar','real','finite','positive'});
names = {'time','x','y','yaw','speed','validRows','state'};
assert(istable(T) && all(ismember(names,T.Properties.VariableNames)), ...
    'Use the table returned by run_task2().');
assert(height(T)>0 && all(isfinite(T{:,names}),'all') && all(diff(T.time)>0));
[cfg,road,modeLabel] = amr.replay_settings(T,2);
ranges = nan(height(T),1);
if ismember('ultrasonicMeasured',T.Properties.VariableNames)
    ranges = T.ultrasonicMeasured;
elseif ismember('scan',T.Properties.VariableNames)
    ranges = T.scan;
end
fig = figure('Name','AMR | Task 2','NumberTitle','off','Color','w', ...
    'Units','normalized','Position',[.04 .08 .91 .81]);
fig.Units = 'pixels';
layout = tiledlayout(fig,3,2,'Padding','compact','TileSpacing','compact');
scene = nexttile(layout,1,[2 1]); cam = nexttile(layout,2,[2 1]);
map = nexttile(layout,5,[1 2]);
teal = [.13 .33 .39]; roof = [.76 .79 .80]; tire = [.055 .06 .065];
hold(scene,'on'); axis(scene,'equal'); axis(scene,'off');
ground = [-3 13 13 -3]; side = [-2 -2 2 2];
patch(scene,ground,side,zeros(1,4),[.87 .88 .87],'EdgeColor','none');
for x = -2:1:12
    plot3(scene,[x x],[-2 2],[.0001 .0001],'Color',[.73 .75 .74]);
end
for y = road.lines
    patch(scene,[0 10 10 0],y+[-.01 -.01 .01 .01],.001*ones(1,4), ...
        tire,'EdgeColor','none');
end
xlim(scene,[-3 13]); ylim(scene,[-2 2]); zlim(scene,[-.01 1]);
for j=1:2
    box = hgtransform('Parent',scene);
    corners = [-1 -1;1 -1;1 1;-1 1].*road.boxSize(1:2)/2 + road.centers(j,:);
    solid(box,corners,.001,road.boxSize(3),road.colors(j,:));
end
car = hgtransform('Parent',scene);
outline = [-.105 -.095;.14 -.095;.196 -.068;.196 .068;.14 .095;-.105 .095];
solid(car,outline,.029,.138,teal);
solid(car,.98*outline,.138,.144,roof);
solid(car,[.17 -.028;.202 -.028;.202 .028;.17 .028],.064,.091,tire);
beam = amr.draw_ultrasonic(car,cfg.sensor);
for signY = [-1 1]
    [a,b,h] = cylinder(.0425,32);
    surface('Parent',car,'XData',a,'YData',signY*(.08225+.0355*h), ...
        'ZData',b+.0425,'FaceColor',tire,'EdgeColor','none');
    for edge = [.08225 .11775]
        patch('Parent',car,'XData',a(1,:),'YData',signY*edge*ones(size(a(1,:))), ...
            'ZData',b(1,:)+.0425,'FaceColor',tire,'EdgeColor','none');
    end
end
camproj(scene,'perspective'); camup(scene,[0 0 1]); camva(scene,30);
light(scene,'Position',[1 -1 2],'Style','infinite');
title(scene,'AMR | Front three-quarter view');

% The optical view is rendered from recorded true pose and saved geometry.
frame = double(amr.camera_image([T.x(1) T.y(1) T.yaw(1)],1:480,road,cfg.camera));
im = image(cam,frame); colormap(cam,[.80 .87 .94;.88 .89 .88;.06 .065 .07;road.colors]);
axis(cam,'image'); axis(cam,'off'); hold(cam,'on');
plot(cam,[320.5 320.5],[241 480],'-','Color',[.10 .65 .76]);
leftPoints = plot(cam,NaN,NaN,'.','Color',[.1 .85 .2],'MarkerSize',7);
rightPoints = plot(cam,NaN,NaN,'.','Color',[.1 .85 .2],'MarkerSize',7);
centerPoints = plot(cam,NaN,NaN,'.','Color',[.9 .1 .12],'MarkerSize',7);
ct = title(cam,'Front camera');

hold(map,'on'); map.Color = [.95 .96 .95];
for y = road.lines
    patch(map,[0 10 10 0],y+[-.01 -.01 .01 .01],tire,'EdgeColor','none');
end
for j=1:2
    corners = [-1 -1;1 -1;1 1;-1 1].*road.boxSize(1:2)/2 + road.centers(j,:);
    patch(map,corners(:,1),corners(:,2),road.colors(j,:),'EdgeColor','none');
end
xline(map,10,'--','Finish'); xlim(map,[-.25 10.4]); ylim(map,[-.32 .75]);
xlabel(map,'Distance along road (m)'); ylabel(map,'Lateral position (m)');
xticks(map,0:10); yticks(map,[-.2 0 .21 .42 .63]); grid(map,'on');
title(map,'Full course and travelled path');
trail = plot(map,NaN,NaN,'LineWidth',2.4,'Color',[0 .52 .58]);
mini = hgtransform('Parent',map);
flat(mini,outline,teal);
flat(mini,[-.085 -.075;.115 -.075;.115 .075;-.085 .075],roof);
for side = [-1 1]
    flat(mini,[-.0425 -.01775;.0425 -.01775;.0425 .01775;-.0425 .01775]+[0 side*.10],tire);
end
flat(mini,[.15 -.03;.20 -.03;.20 .03;.15 .03],tire);
amr.draw_ultrasonic_mini(mini);

az = atan2(-.43,.57); el = .41; distance = .80;
dragging = false; previous = [0 0]; focus = [T.x(1)+.045 T.y(1) .07];
disableDefaultInteractivity(scene);
scene.Toolbar.Visible = 'off';
fig.WindowButtonDownFcn = @startOrbit;
fig.WindowButtonMotionFcn = @dragOrbit;
fig.WindowButtonUpFcn = @endOrbit;
fig.WindowScrollWheelFcn = @zoomOrbit;
labels = ["Right lane","Changing left","Left lane","Changing right", ...
    "Right lane","Stopping at goal","Stopped","Heading hold"];
status = title(layout,'Task 2');
exporting = nargin >= 3 && strlength(string(videoFile)) > 0;
fps = 20;
frameNumber = 0;
if exporting
    fig.Resize = 'off';
    writer = VideoWriter(videoFile,'MPEG-4');
    writer.FrameRate = fps;
    writer.Quality = 92;
    open(writer);
end
timer = tic;
try
while isgraphics(fig)
    if exporting
        elapsed = frameNumber/fps;
    else
        elapsed = toc(timer);
    end
    t = min(T.time(end),T.time(1)+elapsed*playbackSpeed);
    k = find(T.time<=t,1,'last');
    x = T.x(k); y = T.y(k); theta = T.yaw(k); c = cos(theta); s = sin(theta);
    car.Matrix = makehgtform('translate',[x y 0],'zrotate',theta);
    focus = [x+.045*c y+.045*s .07];
    updateView();
    im.CData = double(amr.camera_image([x y theta],1:480,road,cfg.camera));
    [~,~,~,~,observed] = amr.lane_observations([x y theta],road,cfg.camera);
    set(leftPoints,'XData',observed(:,1),'YData',observed(:,3));
    set(rightPoints,'XData',observed(:,2),'YData',observed(:,3));
    set(centerPoints,'XData',mean(observed(:,1:2),2),'YData',observed(:,3));
    amr.update_cone(beam,ranges(k),cfg.sensor);
    ct.String = sprintf('Front camera | %d / 40 rows | Ultrasonic %s', ...
        T.validRows(k),amr.range_text(ranges(k)));
    set(trail,'XData',T.x(1:k),'YData',T.y(1:k));
    mini.Matrix = car.Matrix;
    label = labels(T.state(k));
    stopped = abs(T.speed(k))<1e-8;
    if ismember('yawRate',T.Properties.VariableNames), stopped = stopped && abs(T.yawRate(k))<1e-8; end
    if T.state(k)==6 && stopped, label = 'Finished'; end
    status.String = sprintf('%s | %s | %.2f s | %.2f m | %.2f m/s', ...
        modeLabel,label,T.time(k),x,T.speed(k));
    drawnow;
    if ~isgraphics(fig), break; end
    if exporting
        writeVideo(writer,amr.video_frame(fig));
        frameNumber = frameNumber+1;
    end
    if k==height(T), break; end
    if ~exporting, pause(.025); end
end
catch err
    if exporting, close(writer); end
    rethrow(err);
end
if exporting
    close(writer);
    if ~isgraphics(fig)
        warning('Replay closed before export finished.');
    else
        fprintf('Saved %s (%d frames at %d fps)\n',videoFile,frameNumber,fps);
    end
end

    function updateView()
        campos(scene,focus + distance*[cos(el)*cos(az) cos(el)*sin(az) sin(el)]);
        camtarget(scene,focus);
    end

    function inside = overScene()
        pointer = get(fig,'CurrentPoint');
        bounds = getpixelposition(scene,true);
        inside = pointer(1)>=bounds(1) && pointer(1)<=sum(bounds([1 3])) ...
            && pointer(2)>=bounds(2) && pointer(2)<=sum(bounds([2 4]));
    end

    function startOrbit(~,~)
        dragging = overScene() && strcmp(fig.SelectionType,'normal');
        previous = fig.CurrentPoint;
    end

    function dragOrbit(~,~)
        if ~dragging, return; end
        current = fig.CurrentPoint;
        delta = current-previous;
        previous = current;
        az = az-.009*delta(1);
        el = max(.06,min(1.48,el-.009*delta(2)));
        updateView();
    end

    function endOrbit(~,~)
        dragging = false;
    end

    function zoomOrbit(~,event)
        if ~overScene(), return; end
        distance = max(.34,min(4,distance*1.13^event.VerticalScrollCount));
        updateView();
    end
end

function solid(parent,xy,z0,z1,color)
n = size(xy,1);
vertices = [xy z0*ones(n,1);xy z1*ones(n,1)];
i = (1:n)'; j = mod(i,n)+1;
patch('Parent',parent,'Vertices',vertices,'Faces',[i j j+n i+n], ...
    'FaceColor',color,'EdgeColor','none');
patch('Parent',parent,'Vertices',vertices,'Faces',n+(1:n), ...
    'FaceColor',color,'EdgeColor','none');
end

function flat(parent,xy,color)
patch('Parent',parent,'XData',xy(:,1),'YData',xy(:,2), ...
    'FaceColor',color,'EdgeColor','none');
end

