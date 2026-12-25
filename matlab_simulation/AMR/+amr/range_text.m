function text = range_text(value)
if isnan(value)
    text = 'invalid';
elseif value == inf
    text = 'clear';
elseif value == -inf
    text = 'too close';
else
    text = sprintf('%.3f m',value);
end
end
