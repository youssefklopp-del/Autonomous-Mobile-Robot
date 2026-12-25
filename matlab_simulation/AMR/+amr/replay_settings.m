function [cfg,road,label] = replay_settings(T,task)
% New runs carry exact geometry. Older tables use the old reference world.
cfg = amr.configuration(false,443);
road = struct('goal',10,'lines',[-.21 .21],'tapeWidth',.02, ...
    'centers',zeros(0,2),'boxSize',[.18 .18 .18],'colors',zeros(0,3));
if task == 2
    road.lines = [-.21 .21 .63]; road.centers = [4 0;8 .42];
    road.colors = [.82 .13 .12;.15 .64 .26];
end
label = 'Legacy data';
metadata = T.Properties.UserData;
if isstruct(metadata) && isfield(metadata,'configuration') && isfield(metadata,'road')
    cfg = metadata.configuration; road = metadata.road; label = 'Baseline';
    if cfg.noiseEnabled, label = sprintf('Noise ON | seed %d',cfg.seed); end
end
end
