function [distance, hitPoint] = ultrasonic(pose, road, sensor)
% Ideal first echo in the sampled circular 3D ultrasonic cone.
% pose is ground-plane [x,y,yaw]; sensor.origin uses base_footprint coordinates.
azimuth = linspace(-sensor.fieldOfView/2,sensor.fieldOfView/2,sensor.horizontalSamples);
elevation = linspace(-sensor.fieldOfView/2,sensor.fieldOfView/2,sensor.verticalSamples);
[azimuth,elevation] = meshgrid(azimuth,elevation);
local = [cos(elevation(:)).*cos(azimuth(:)), ...
    cos(elevation(:)).*sin(azimuth(:)),sin(elevation(:))];
local = local(local(:,1) >= cos(sensor.fieldOfView/2)-1e-9,:);
tilt = sensor.upwardTilt; yaw = pose(3);
rotationTilt = [cos(tilt) 0 -sin(tilt);0 1 0;sin(tilt) 0 cos(tilt)];
rotationYaw = [cos(yaw) -sin(yaw) 0;sin(yaw) cos(yaw) 0;0 0 1];
directions = local*(rotationYaw*rotationTilt)';
origin = [pose(1:2) 0] + sensor.origin*rotationYaw';
depths = inf(size(directions,1),1);
down = directions(:,3) < -1e-12;
depths(down) = -origin(3)./directions(down,3);
depths(depths < 0) = inf;

for j = 1:size(road.centers,1)
    center = [road.centers(j,:) road.boxSize(3)/2];
    lower = center-road.boxSize/2;
    upper = center+road.boxSize/2;
    entry = -inf(size(depths)); leave = inf(size(depths));
    for axis = 1:3
        component = directions(:,axis);
        parallel = abs(component) < 1e-12;
        divisor = component; divisor(parallel) = 1;
        a = (lower(axis)-origin(axis))./divisor;
        b = (upper(axis)-origin(axis))./divisor;
        axisEntry = min(a,b); axisLeave = max(a,b);
        axisEntry(parallel) = -inf; axisLeave(parallel) = inf;
        if origin(axis) < lower(axis) || origin(axis) > upper(axis)
            axisEntry(parallel) = inf; axisLeave(parallel) = -inf;
        end
        entry = max(entry,axisEntry); leave = min(leave,axisLeave);
    end
    entry = max(entry,0);
    hit = entry <= leave;
    depths(hit) = min(depths(hit),entry(hit));
end
[nearest,index] = min(depths);
distance = inf; hitPoint = [NaN NaN NaN];
if isfinite(nearest) && nearest <= sensor.maximum+1e-10
    hitPoint = origin+nearest*directions(index,:);
    if nearest < sensor.minimum-1e-10
        distance = -inf;
    else
        distance = max(sensor.minimum,min(sensor.maximum,nearest));
    end
end
end
