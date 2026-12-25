function [contact,outside] = violations(pose,road)
% Conservative complete-vehicle footprint, evaluated against true pose.
a = [cos(pose(3)) sin(pose(3))]; b = [-a(2) a(1)];
center = pose(1:2)+.0475*a; hx = .1525; hy = .11775;
extent = hx*abs(a(2))+hy*abs(b(2));
outside = max([0,road.lines(1)+road.tapeWidth/2-center(2)+extent, ...
    center(2)+extent-road.lines(end)+road.tapeWidth/2]);
axes = [a;b;eye(2)]; contact = false;
for j = 1:size(road.centers,1)
    radii = hx*abs(axes*a')+hy*abs(axes*b')+abs(axes)*road.boxSize(1:2)'/2;
    contact = contact || all(abs(axes*(center-road.centers(j,:))') <= radii);
end
end
