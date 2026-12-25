function [T,summary] = run_task1(showPlot,noiseEnabled,seed,saveResults)
% Task 1 with an ideal default and an optional ROS-matched noise experiment.
if nargin < 1 || isempty(showPlot), showPlot = true; end
if nargin < 2 || isempty(noiseEnabled), noiseEnabled = false; end
if nargin < 3 || isempty(seed), seed = 443; end
if nargin < 4 || isempty(saveResults), saveResults = true; end
taskDirectory = fileparts(mfilename('fullpath'));
addpath(fileparts(taskDirectory));
cfg = amr.configuration(noiseEnabled,seed);
road = struct('goal',cfg.goal,'lines',[-.21 .21],'tapeWidth',.02, ...
    'centers',zeros(0,2),'boxSize',[.20 .20 .24],'colors',zeros(0,3));
noise = amr.NoiseModel(cfg);
pose = [0 0 0]; estimate = pose; v = 0; w = 0;
seen = false; endCount = 0; confirmed = false; reachedGoal = false;
finished = false; stopReason = ''; lastState = -1;
names = {'time','x','y','yaw','odomX','speed','yawRate','validRows','state', ...
    'odomY','imuYaw','ultrasonicClean','ultrasonicMeasured','measuredSpeed', ...
    'measuredYawRate','cmdV','cmdW','appliedV','appliedW','nearError','farError', ...
    'collision','outerViolation'};
data = nan(round(cfg.maxTime/cfg.dt)+1,numel(names));
messages = "TASK 1 | mode="+string(cfg.mode)+" | seed="+string(cfg.seed);
fprintf('%s\n',messages);
for k = 1:size(data,1)
    t = (k-1)*cfg.dt;
    cleanRange = amr.ultrasonic(pose,road,cfg.sensor);
    [measuredV,measuredGyro,range] = noise.measure(v,w,cleanRange);
    if k > 1
        estimate = amr.advance(estimate,measuredV*cfg.dt,measuredGyro*cfg.dt);
    end
    [near,far,count,endpoint] = amr.lane_observations(pose,road,cfg.camera);
    valid = count >= 3;
    if valid && ~endpoint, seen = true; end
    if valid && endpoint && seen, endCount = endCount+1; else, endCount = 0; end
    if endCount >= 3 && ~confirmed
        confirmed = true;
        line = sprintf('Tape end visually confirmed at %.3f m',estimate(1));
        messages(end+1,1) = string(line); fprintf('%s\n',line); %#ok<AGROW>
    end
    [contact,outside] = amr.violations(pose,road);
    remaining = cfg.goal-estimate(1);
    reachedGoal = reachedGoal || remaining <= 0;
    cmd = 0; turn = 0;
    if contact || outside > .0001
        state = 4; stopReason = 'True vehicle footprint crossed a road boundary';
    elseif reachedGoal
        state = 3;
    else
        if valid
            state = 1;
            turn = .65*near+.50*far-.20*measuredGyro;
            target = .18/(1+1.5*abs(near));
            if confirmed, target = min(target,.10); end
        elseif confirmed
            state = 2;
            turn = -1.2*estimate(3)-.20*measuredGyro;
            target = .10;
        else
            state = 0; target = 0;
        end
        if state ~= 0
            target = min(target,max(.04,.8*remaining));
            cmd = min(.25,max(0,target+.35*(target-measuredV)));
            turn = max(-.8,min(.8,turn));
        end
    end
    if state == 2 && lastState ~= 2
        line = sprintf('Camera-to-heading transition at %.3f m; %.3f m remaining',estimate(1),remaining);
        messages(end+1,1) = string(line); fprintf('%s\n',line); %#ok<AGROW>
    end
    lastState = state;
    [appliedV,appliedW] = noise.command(cmd,turn);
    data(k,:) = [t pose estimate(1) v w count state estimate(2:3) cleanRange ...
        range measuredV measuredGyro cmd turn appliedV appliedW near far contact outside];
    if mod(k-1,round(cfg.progressPeriod/cfg.dt)) == 0
        line = sprintf(['PROGRESS | %s | t=%.2f s | x_est=%.3f/%.2f m | ' ...
            'v_true=%.3f | v_measured=%.3f | cmd=%.3f | applied=%.3f | rows=%d | state=%d'], ...
            upper(cfg.mode),t,estimate(1),cfg.goal,v,measuredV,cmd,appliedV,count,state);
        messages(end+1,1) = string(line); fprintf('%s\n',line); %#ok<AGROW>
    end
    if state == 4, break; end
    if state == 3 && abs(v) < 1e-8 && abs(w) < 1e-8
        finished = true; break;
    end
    [pose,v,w] = amr.plant_step(pose,v,w,appliedV,appliedW,cfg);
end
T = array2table(data(1:k,:),'VariableNames',names);
if ~finished && isempty(stopReason), stopReason = 'Maximum simulation time reached'; end
summary = struct('task',1,'finished',finished,'seconds',T.time(end), ...
    'mode',cfg.mode,'seed',cfg.seed,'collision',any(T.collision), ...
    'maxOuterViolation_m',max(T.outerViolation),'maxCenterError_m',max(abs(T.y)), ...
    'finalPose',[T.x(end) T.y(end) T.yaw(end)], ...
    'estimatedFinalPose',[T.odomX(end) T.odomY(end) T.imuYaw(end)], ...
    'finalPositionError_m',hypot(T.x(end)-T.odomX(end),T.y(end)-T.odomY(end)), ...
    'stopReason',stopReason);
line = sprintf(['Finished=%d | mode=%s | t=%.2f s | x_true=%.3f m | x_est=%.3f m | ' ...
    'max center error=%.4f m | outside=%.4f m'], ...
    finished,cfg.mode,summary.seconds,T.x(end),T.odomX(end),summary.maxCenterError_m,summary.maxOuterViolation_m);
messages(end+1,1) = string(line); fprintf('%s\n',line);
if ~finished
    messages(end+1,1) = "STOPPED | "+string(stopReason);
    fprintf('STOPPED | %s\n',stopReason);
end
T.Properties.UserData = struct('configuration',cfg,'road',road,'summary',summary);
if saveResults
    [T,summary] = amr.save_results(T,summary,cfg,road,taskDirectory,messages);
end
if showPlot
    figure('Name',['Task 1 results | ' cfg.mode]); tiledlayout(3,1);
    nexttile; plot(T.x,T.y,T.odomX,T.odomY,'--'); hold on;
    yline(.20,'k'); yline(-.20,'k'); grid on;
    xlabel('Along road (m)'); ylabel('Lateral (m)'); legend('True','Estimated');
    nexttile; plot(T.time,T.speed,T.time,T.measuredSpeed,'--'); grid on;
    ylabel('Speed (m/s)'); legend('True','Measured');
    nexttile; plot(T.time,T.cmdV,T.time,T.appliedV,'--'); grid on;
    xlabel('Time (s)'); ylabel('Command (m/s)'); legend('Requested','Applied');
end
end
