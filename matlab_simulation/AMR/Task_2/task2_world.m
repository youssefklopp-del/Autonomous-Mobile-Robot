function road = task2_world()
% Nominal road in metres; boxes and footprint are schematic.
road.goal = 10;
road.lines = [-.21 .21 .63];
road.tapeWidth = .02;
road.centers = [4 0; 8 .42];
road.boxSize = [.20 .20 .24];
road.colors = [.82 .13 .12; .15 .64 .26];
end
