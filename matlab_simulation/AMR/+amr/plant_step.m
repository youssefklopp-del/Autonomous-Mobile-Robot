function [pose, v, w] = plant_step(pose, v, w, appliedV, appliedW, cfg)
% The applied command affects the true plant before sensor measurements.
v = v + max(-cfg.linearAcceleration*cfg.dt, ...
    min(cfg.linearAcceleration*cfg.dt,appliedV-v));
w = w + max(-cfg.angularAcceleration*cfg.dt, ...
    min(cfg.angularAcceleration*cfg.dt,appliedW-w));
wheelRates = [v-cfg.wheelSeparation*w/2,v+cfg.wheelSeparation*w/2]/cfg.wheelRadius;
distance = cfg.wheelRadius*mean(wheelRates)*cfg.dt;
headingChange = cfg.wheelRadius*diff(wheelRates)*cfg.dt/cfg.wheelSeparation;
pose = amr.advance(pose,distance,headingChange);
end
