function out = pcmerge(a, b, step)
% Octave shim for MATLAB's pcmerge: concatenate and grid-average.
C = [];
if ~isempty(a.Color) && ~isempty(b.Color), C = [a.Color; b.Color]; end
out = pcdownsample(pointCloud([a.Location; b.Location], 'Color', C), 'gridAverage', step);
end
