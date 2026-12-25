function update_cone(beam,range,sensor)
% Match RViz's behaviour by drawing a cone only for a detected echo.
if isnan(range) || range == inf
    beam.Visible = 'off'; return;
end
displayLength = range; alpha = .10;
if range == -inf, displayLength = sensor.minimum; end
displayLength = max(sensor.minimum,min(sensor.maximum,displayLength));
theta = linspace(0,2*pi,41); radius = displayLength*tan(sensor.fieldOfView/2);
beam.XData = [zeros(size(theta));displayLength*ones(size(theta))];
beam.YData = [zeros(size(theta));radius*cos(theta)];
beam.ZData = [zeros(size(theta));radius*sin(theta)];
beam.FaceAlpha = alpha; beam.Visible = 'on';
end
