function beam = draw_ultrasonic(parent,sensor)
% Geometry is expressed relative to the same measurement origin as the sensor.
module = hgtransform('Parent',parent,'Tag','UltrasonicModule');
module.Matrix = makehgtform('translate',sensor.origin,'yrotate',-sensor.upwardTilt);
box(module,[-.016 0 0],[.003 .045 .022],[.05 .22 .65]);
for side = [-1 1]
    cylinderX(module,-.014,-.002,side*.012,.008,[.65 .67 .70]);
    cylinderX(module,-.002,-.0016,side*.012,.0062,[.03 .03 .03]);
end
beam = surface('Parent',module,'XData',zeros(2,41),'YData',zeros(2,41), ...
    'ZData',zeros(2,41),'FaceColor',[.15 .67 .71],'FaceAlpha',.04, ...
    'EdgeColor','none','Tag','UltrasonicCone','HitTest','off');
end

function box(parent,center,size,color)
vertices = [-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1; ...
    -1 -1 1;1 -1 1;1 1 1;-1 1 1].*size/2+center;
faces = [1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
patch('Parent',parent,'Vertices',vertices,'Faces',faces,'FaceColor',color,'EdgeColor','none');
end

function cylinderX(parent,x0,x1,y,radius,color)
[a,b,h] = cylinder(radius,32);
surface('Parent',parent,'XData',x0+(x1-x0)*h,'YData',a+y,'ZData',b, ...
    'FaceColor',color,'EdgeColor','none');
for x = [x0 x1]
    patch('Parent',parent,'XData',x*ones(size(a(1,:))), ...
        'YData',a(1,:)+y,'ZData',b(1,:),'FaceColor',color,'EdgeColor','none');
end
end
