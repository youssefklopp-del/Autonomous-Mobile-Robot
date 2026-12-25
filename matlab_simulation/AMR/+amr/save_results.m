function [T,summary] = save_results(T,summary,cfg,road,taskDirectory,messages)
parent = fullfile(taskDirectory,'results',cfg.mode);
if ~isfolder(parent), mkdir(parent); end
tag = ['run_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))];
destination = fullfile(parent,tag); suffix = 0;
while isfolder(destination)
    suffix = suffix+1; destination = fullfile(parent,sprintf('%s_%d',tag,suffix));
end
mkdir(destination);
summary.resultsDirectory = destination;
T.Properties.UserData = struct('configuration',cfg,'road',road,'summary',summary);
save(fullfile(destination,'results.mat'),'T','summary','cfg','road');
writetable(T,fullfile(destination,'trajectory.csv'));
writeText(fullfile(destination,'run.log'),messages);
lines = ["Task "+string(summary.task); "Mode "+string(cfg.mode); ...
    "Seed "+string(cfg.seed); "Finished "+string(summary.finished); ...
    "Seconds "+string(summary.seconds); "True final pose [x y yaw] "+string(mat2str(summary.finalPose,8)); ...
    "Estimated final pose [x y yaw] "+string(mat2str(summary.estimatedFinalPose,8)); ...
    "Collision "+string(summary.collision); "Outer violation (m) "+string(summary.maxOuterViolation_m); ...
    "Final position estimation error (m) "+string(summary.finalPositionError_m)];
if isfield(summary,'changes'), lines(end+1) = "Lane changes "+string(summary.changes); end
writeText(fullfile(destination,'summary.txt'),lines);
writeText(fullfile(destination,'configuration.json'),string(jsonencode(cfg,'PrettyPrint',true)));
fprintf('Results saved in %s\n',destination);
end

function writeText(path,lines)
[file,message] = fopen(path,'w');
assert(file >= 0,'Could not open %s: %s',path,message);
cleanup = onCleanup(@() fclose(file)); %#ok<NASGU>
for i = 1:numel(lines), fprintf(file,'%s\n',char(lines(i))); end
end
