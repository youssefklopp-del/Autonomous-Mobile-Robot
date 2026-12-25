function [near,far,count,endpoint,points] = lane_observations(pose,road,camera)
imageData = amr.camera_image(pose,camera.rows,road,camera);
errors = nan(numel(camera.rows),1);
points = nan(numel(camera.rows),3);
cx = (camera.width+1)/2;
for row = 1:numel(camera.rows)
    edges = diff([false imageData(row,:)==3 false]);
    centers = (find(edges==1)+find(edges==-1)-1)/2;
    left = centers(centers <= cx); right = centers(centers > cx);
    if ~isempty(left) && ~isempty(right)
        points(row,:) = [left(end),right(1),camera.rows(row)];
        errors(row) = (cx-(left(end)+right(1))/2)/(camera.width/2);
    end
end
valid = isfinite(errors); e = errors(valid); count = numel(e);
near = NaN; far = NaN; endpoint = false;
if count >= 3
    group = max(1,floor(count/3));
    near = median(e(end-group+1:end)); far = median(e(1:group));
    endpoint = ~any(valid(1:5)) && any(valid(end-5:end));
end
points = points(valid,:);
end
