function pixels = video_frame(fig)
% MPEG-4 dimensions must be even. Keep a fixed frame size throughout export.
frame = getframe(fig);
height = 2*floor(size(frame.cdata,1)/2);
width = 2*floor(size(frame.cdata,2)/2);
pixels = frame.cdata(1:height,1:width,:);
end
