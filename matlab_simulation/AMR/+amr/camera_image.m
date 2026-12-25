function imageData = camera_image(pose, rows, road, cfg)
% Indexed optical image from true pose and actual world geometry.
f = cfg.width/2/tan(cfg.horizontalFov/2);
cx = (cfg.width+1)/2; cy = (cfg.heightPixels+1)/2;
lateral = (cx-(1:cfg.width))/f;
vertical = (cy-rows(:))/f;
c = cos(pose(3)); s = sin(pose(3));
origin = [pose(1)+cfg.forwardOffset*c pose(2)+cfg.forwardOffset*s cfg.height];
dx = c-lateral*s; dy = s+lateral*c;
ground = -cfg.height./vertical; ground(ground <= 0) = inf;
imageData = ones(numel(rows),cfg.width,'uint8');
below = isfinite(ground); imageData(below,:) = 2;
x = origin(1)+ground(below).*dx;
y = origin(2)+ground(below).*dy;
tape = false(size(x));
for edge = road.lines
    tape = tape | abs(y-edge) <= road.tapeWidth/2;
end
imageData(below,:) = uint8(2+(tape & x >= 0 & x <= road.goal));
nearest = repmat(ground,1,cfg.width);
for j = 1:size(road.centers,1)
    [ax,bx] = slab(origin(1),dx,road.centers(j,1),road.boxSize(1));
    [ay,by] = slab(origin(2),dy,road.centers(j,2),road.boxSize(2));
    [az,bz] = slab(origin(3),vertical,road.boxSize(3)/2,road.boxSize(3));
    enter = max(max(ax,ay),az); leave = min(min(bx,by),bz);
    hit = enter >= .05 & enter <= 20 & enter <= leave & enter < nearest;
    imageData(hit) = 3+j; nearest(hit) = enter(hit);
end
end

function [lo,hi] = slab(origin,direction,center,width)
parallel = abs(direction) < 1e-12;
direction(parallel) = 1;
a = (center-width/2-origin)./direction;
b = (center+width/2-origin)./direction;
lo = min(a,b); hi = max(a,b);
lo(parallel) = -inf; hi(parallel) = inf;
if abs(origin-center) > width/2, hi(parallel) = -inf; end
end
