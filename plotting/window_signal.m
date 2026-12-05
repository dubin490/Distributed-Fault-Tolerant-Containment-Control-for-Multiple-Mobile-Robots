function [time, values] = window_signal(time, values, window)
%WINDOW_SIGNAL Retain all original points and interpolate exact window ends.
arguments
    time (:,1) double
    values (:,:) double
    window (1,2) double
end
assert(window(2) > window(1) && window(1) >= time(1) && window(2) <= time(end), ...
    'Window must be covered by the record.');
inside = time > window(1) & time < window(2);
values = [interp1(time, values, window(1)); values(inside,:); interp1(time, values, window(2))];
time = [window(1); time(inside); window(2)];
end
