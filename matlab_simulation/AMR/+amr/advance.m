function pose = advance(pose, distance, headingChange)
midpoint = pose(3) + headingChange/2;
pose = pose + [distance*cos(midpoint),distance*sin(midpoint),headingChange];
pose(3) = atan2(sin(pose(3)),cos(pose(3)));
end
