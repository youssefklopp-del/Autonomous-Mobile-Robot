function draw_ultrasonic_mini(parent)
% Top-view projection of the board and the two forward-facing transducers.
rectangle(parent,[.1975 -.0225;.2005 -.0225;.2005 .0225;.1975 .0225],[.05 .22 .65]);
for side = [-1 1]
    rectangle(parent,[.201 -.008;.213 -.008;.213 .008;.201 .008]+[0 side*.012],[.65 .67 .70]);
    rectangle(parent,[.2125 -.006;.214 -.006;.214 .006;.2125 .006]+[0 side*.012],[.03 .03 .03]);
end
end

function rectangle(parent,xy,color)
patch('Parent',parent,'XData',xy(:,1),'YData',xy(:,2),'FaceColor',color,'EdgeColor','none');
end
