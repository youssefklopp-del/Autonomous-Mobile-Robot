function imageData = task2_camera(pose,rows,road)
% Compatibility entry point for the shared pinhole camera renderer.
addpath(fileparts(fileparts(mfilename('fullpath'))));
cfg = amr.configuration(false,443);
imageData = amr.camera_image(pose,rows,road,cfg.camera);
end
