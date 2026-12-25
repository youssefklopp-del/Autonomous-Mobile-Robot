function cfg = configuration(noiseEnabled, seed)
% Shared geometric and experimental settings for the two standalone tasks.
if nargin < 1, noiseEnabled = false; end
if nargin < 2, seed = 443; end
validateattributes(noiseEnabled, {'logical','numeric'}, {'scalar','real','finite'});
assert(noiseEnabled == 0 || noiseEnabled == 1, 'noiseEnabled must be true or false.');
validateattributes(seed, {'numeric'}, {'scalar','integer','nonnegative','<=',2^32-4});
cfg.dt = 0.05;
cfg.wheelRadius = 0.0425;
cfg.wheelSeparation = 0.20;
cfg.linearAcceleration = 1.5;
cfg.angularAcceleration = 4;
cfg.goal = 10;
cfg.maxTime = 180;
cfg.noiseEnabled = logical(noiseEnabled);
cfg.seed = double(seed);
cfg.mode = 'baseline';
if cfg.noiseEnabled, cfg.mode = 'noise'; end
cfg.progressPeriod = 5;
cfg.sensor = struct('minimum',0.03,'maximum',2.0,'fieldOfView',deg2rad(15), ...
    'horizontalSamples',31,'verticalSamples',15,'updateRate',20, ...
    'origin',[0.215 0 0.0415],'upwardTilt',deg2rad(8));
cfg.noise = struct('motionLinearStd',0.002,'motionAngularStd',0.005, ...
    'correlationTime',0.4,'gyroStd',0.0015,'wheelSpeedStd',0.001, ...
    'ultrasonicStd',0.005);
cfg.camera = struct('height',0.075,'forwardOffset',0.18, ...
    'horizontalFov',1.0472,'width',640,'heightPixels',480, ...
    'rows',round(linspace(268,335,40))');
cfg.measurementPeriod = cfg.dt;
cfg.timingNote = ['Standalone measurements are sampled at 20 Hz. ROS gyro, ' ...
    'odometry and camera rates differ; noise trajectories are approximate.'];
end
