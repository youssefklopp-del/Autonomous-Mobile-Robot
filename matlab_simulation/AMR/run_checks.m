function report = run_checks()
% Native MATLAB verification. Run from the delivered AMR project folder.
root = fileparts(mfilename('fullpath'));
previousPath = path; cleanup = onCleanup(@() path(previousPath)); %#ok<NASGU>
addpath(root,fullfile(root,'Task_1'),fullfile(root,'Task_2'));
cfg = amr.configuration(false,443);
road = task2_world();
empty = road; empty.centers = zeros(0,2);
assert(amr.ultrasonic([0 0 0],empty,cfg.sensor) == inf,'Empty cone should be clear.');
known = road; known.centers = [1.315 0];
assert(abs(amr.ultrasonic([0 0 0],known,cfg.sensor)-1) < .001,'Known distance failed.');
known.centers = [1.315 .42];
assert(amr.ultrasonic([0 0 0],known,cfg.sensor) == inf,'Adjacent-lane obstacle entered cone.');
known.centers = [.325 0];
assert(amr.ultrasonic([0 0 0],known,cfg.sensor) == -inf,'Below-minimum echo failed.');
fprintf('PASS ultrasonic empty, known-distance, adjacent-lane and close-echo checks\n');

cfg = amr.configuration(true,443);
a = amr.NoiseModel(cfg); b = amr.NoiseModel(cfg);
globalBefore = rng;
for k = 1:200
    [va,wa] = a.command(.16,0); [vb,wb] = b.command(.16,0);
    assert(isequal([va wa],[vb wb]),'Fixed seed is not repeatable.');
    assert(abs(va-.16) <= .006+eps && abs(wa) <= .015+eps,'Motion noise exceeded bounds.');
end
[v,w] = a.command(0,0); assert(v==0 && w==0,'Stop must remain exact.');
for value = [inf -inf NaN]
    [~,~,measured] = a.measure(.16,0,value);
    assert(isequaln(value,measured),'Echo validity semantics changed.');
end
assert(isequaln(globalBefore,rng),'Experiment changed the global RNG.');
fprintf('PASS noise repeatability, bounds, zero stop, echo semantics and local RNG\n');

rows = cell(0,10);
for task = 1:2
    for enabled = [false true]
        seeds = 443;
        if enabled, seeds = [443 444 445]; end
        for seed = seeds
            noiseEnabled = enabled;
            if task == 1
                captured = evalc('[T,S] = run_task1(false,noiseEnabled,seed,false);');
            else
                captured = evalc('[T,S] = run_task2(false,noiseEnabled,seed,false);');
            end
            assert(S.finished,'Task %d failed. %s',task,captured);
            assert(~S.collision && S.maxOuterViolation_m <= .0001,'True footprint check failed.');
            if task == 2, assert(S.changes==2,'Expected two lane changes.'); end
            assert(all(diff(T.time)>0),'Table time is not increasing.');
            if ~enabled
                assert(isequal(T.cmdV,T.appliedV) && isequal(T.cmdW,T.appliedW));
                assert(isequal(T.speed,T.measuredSpeed));
                assert(isequal(T.yawRate,T.measuredYawRate));
                assert(isequaln(T.ultrasonicClean,T.ultrasonicMeasured));
            end
            stop = T.cmdV==0 & T.cmdW==0;
            assert(all(T.appliedV(stop)==0 & T.appliedW(stop)==0));
            rows(end+1,:) = {task,string(S.mode),seed,S.finished,S.seconds, ...
                S.finalPose(1),S.finalPose(2),S.finalPose(3),S.finalPositionError_m,S.maxOuterViolation_m}; %#ok<AGROW>
            fprintf('PASS Task %d | %s | seed=%d | t=%.2f s\n',task,S.mode,seed,S.seconds);
        end
    end
end
report = cell2table(rows,'VariableNames',{'task','mode','seed','finished','seconds', ...
    'trueX','trueY','trueYaw','finalPositionError_m','outerViolation_m'});
writetable(report,fullfile(root,'validation_results.csv'));
disp(report);
fprintf('Native MATLAB checks completed. Animation and MP4 export can be checked using RUN_COMMANDS.m.\n');
end
