function [T,summary] = run_task2(showPlot,noiseEnabled,seed,saveResults)
% Camera following and sensor-triggered lane changes with optional noise.
if nargin < 1 || isempty(showPlot), showPlot = true; end
if nargin < 2 || isempty(noiseEnabled), noiseEnabled = false; end
if nargin < 3 || isempty(seed), seed = 443; end
if nargin < 4 || isempty(saveResults), saveResults = true; end
taskDirectory = fileparts(mfilename('fullpath'));
addpath(fileparts(taskDirectory));
cfg = amr.configuration(noiseEnabled,seed); road = task2_world();
noise = amr.NoiseModel(cfg);
pose = [0 0 0]; estimate = pose; v = 0; w = 0;
phase = 1; changes = 0; shiftX = 0; shiftY = 0; targetY = 0;
lastGood = -inf; rearmed = true; finished = false; stopReason = '';
events = zeros(0,3);
names = {'time','x','y','yaw','odomX','odomY','imuYaw','speed','yawRate', ...
    'validRows','state','scan','cmdV','cmdW','changes','collision','outerViolation', ...
    'ultrasonicClean','measuredSpeed','measuredYawRate','appliedV','appliedW','nearError','farError'};
data = nan(round(cfg.maxTime/cfg.dt)+1,numel(names));
messages = "TASK 2 | mode="+string(cfg.mode)+" | seed="+string(cfg.seed);
fprintf('%s\n',messages);
for k = 1:size(data,1)
    t = (k-1)*cfg.dt;
    cleanRange = amr.ultrasonic(pose,road,cfg.sensor);
    [measuredV,measuredGyro,range] = noise.measure(v,w,cleanRange);
    if k > 1
        estimate = amr.advance(estimate,measuredV*cfg.dt,measuredGyro*cfg.dt);
    end
    [near,far,count] = amr.lane_observations(pose,road,cfg.camera);
    [contact,outside] = amr.violations(pose,road);
    remaining = road.goal-estimate(1); cmd = 0; turn = 0;
    if ~ismember(phase,[6 7])
        if contact || outside > .0001 || range < .15 || isnan(range)
            phase = 7; stopReason = 'Collision, road-boundary violation or invalid/too-close range';
        elseif remaining <= 0
            centered = estimate(1)-lastGood >= 0 && estimate(1)-lastGood < .9;
            if changes == 2 && centered && abs(estimate(2)) <= .10 && abs(estimate(3)) <= pi/30
                phase = 6;
            else
                phase = 7; stopReason = 'Goal reached outside finish checks';
            end
        end
    end
    if ismember(phase,[1 3 5])
        if range > .88, rearmed = true; end
        if rearmed && changes < 2 && range <= .76
            events(end+1,:) = [t estimate(1) range]; %#ok<AGROW>
            direction = 'LEFT'; if changes == 1, direction = 'RIGHT'; end
            line = sprintf('OBSTACLE %d DETECTED | ultrasonic=%.3f m | x_est=%.3f m | changing %s', ...
                changes+1,range,estimate(1),direction);
            messages(end+1,1) = string(line); fprintf('%s\n',line); %#ok<AGROW>
            phase = phase+1; shiftX = estimate(1); shiftY = estimate(2);
            targetY = .42*(changes == 0); rearmed = false;
        end
    end
    if phase == 2 || phase == 4
        u = min(1,max(0,(estimate(1)-shiftX)/.78));
        ref = shiftY+(targetY-shiftY)*(3*u^2-2*u^3);
        slope = (targetY-shiftY)*6*u*(1-u)/.78;
        curvature = (targetY-shiftY)*(6-12*u)/.78^2/(1+slope^2)^1.5*(u < 1);
        headingError = atan(slope)+atan2(ref-estimate(2),.20)-estimate(3);
        headingError = atan2(sin(headingError),cos(headingError));
        cmd = .11; turn = max(-1.25,min(1.25,cmd*curvature+2.2*headingError));
        if u == 1 && abs(targetY-estimate(2)) < .055 && abs(estimate(3)) < .15
            changes = changes+1; phase = phase+1;
            line = sprintf('LANE CHANGE %d COMPLETE | x_est=%.3f m | y_est=%+.3f m',changes,estimate(1),estimate(2));
            messages(end+1,1) = string(line); fprintf('%s\n',line); %#ok<AGROW>
        elseif estimate(1)-shiftX > .78+.55
            phase = 7; cmd = 0; turn = 0; stopReason = 'Lane change did not settle';
        end
    elseif ismember(phase,[1 3 5])
        if count >= 3
            if phase == 5 && max(abs([near far])) < .12, lastGood = estimate(1); end
            cmd = min(.16-.06*(phase == 5),max(.025,.55*remaining));
            turn = max(-.75,min(.75,.65*near+.50*far-.20*measuredGyro));
        elseif phase == 5 && remaining <= .85 && estimate(1)-lastGood <= .20 && abs(estimate(3)) <= pi/18
            phase = 8;
            line = sprintf('RIGHT LANE IMAGE LOST | x_est=%.3f m | heading hold',estimate(1));
            messages(end+1,1) = string(line); fprintf('%s\n',line); %#ok<AGROW>
        end
    end
    if phase == 8
        cmd = min(.075,max(.025,.55*remaining));
        turn = max(-.35,min(.35,-1.8*estimate(3)-.12*measuredGyro));
    end
    [appliedV,appliedW] = noise.command(cmd,turn);
    data(k,:) = [t pose estimate v w count phase range cmd turn changes contact outside ...
        cleanRange measuredV measuredGyro appliedV appliedW near far];
    if mod(k-1,round(cfg.progressPeriod/cfg.dt)) == 0
        line = sprintf(['PROGRESS | %s | t=%.2f s | x_est=%.3f/%.2f m | y_est=%+.3f m | ' ...
            'ultrasonic=%.3f m | cmd=%.3f | applied=%.3f | changes=%d | state=%d'], ...
            upper(cfg.mode),t,estimate(1),cfg.goal,estimate(2),range,cmd,appliedV,changes,phase);
        messages(end+1,1) = string(line); fprintf('%s\n',line); %#ok<AGROW>
    end
    if phase == 7, break; end
    if phase == 6 && abs(v) < 1e-8 && abs(w) < 1e-8
        finished = true; break;
    end
    [pose,v,w] = amr.plant_step(pose,v,w,appliedV,appliedW,cfg);
end
T = array2table(data(1:k,:),'VariableNames',names);
T.ultrasonicMeasured = T.scan; % Retain the original scalar column for old callers.
if ~finished && isempty(stopReason), stopReason = 'Maximum simulation time reached'; end
summary = struct('task',2,'finished',finished,'seconds',T.time(end), ...
    'mode',cfg.mode,'seed',cfg.seed,'changes',changes,'collision',any(T.collision), ...
    'maxOuterViolation_m',max(T.outerViolation), ...
    'finalPose',[T.x(end) T.y(end) T.yaw(end)], ...
    'estimatedFinalPose',[T.odomX(end) T.odomY(end) T.imuYaw(end)], ...
    'finalPositionError_m',hypot(T.x(end)-T.odomX(end),T.y(end)-T.odomY(end)), ...
    'eventsTimeXRange',events,'stopReason',stopReason);
line = sprintf(['Finished=%d | mode=%s | t=%.2f s | x_true=%.3f m | y_true=%+.3f m | ' ...
    'changes=%d | collision=%d | outside=%.4f m'], ...
    finished,cfg.mode,summary.seconds,T.x(end),T.y(end),changes,summary.collision,summary.maxOuterViolation_m);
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
    figure('Name',['Task 2 results | ' cfg.mode]); tiledlayout(3,1);
    nexttile; plot(T.time,T.speed,T.time,T.measuredSpeed,'--'); grid on;
    ylabel('Speed (m/s)'); legend('True','Measured');
    nexttile; plot(T.time,T.ultrasonicClean,T.time,T.ultrasonicMeasured,'.'); hold on;
    yline(.76,'--'); ylim([0 cfg.sensor.maximum+.1]); grid on;
    ylabel('Ultrasonic (m)'); legend('Clean','Measured','Trigger');
    nexttile; plot(T.time,T.y,T.time,T.odomY,'--'); grid on;
    ylabel('Lateral (m)'); xlabel('Time (s)'); legend('True','Estimated');
end
end
