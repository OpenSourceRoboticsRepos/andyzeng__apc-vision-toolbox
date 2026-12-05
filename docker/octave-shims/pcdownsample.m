function out = pcdownsample(pc, method, step)
% Octave shim for MATLAB's pcdownsample(pc,'gridAverage',gridStep): average points per voxel.
if ~strcmpi(method, 'gridAverage'), error('pcdownsample shim: only gridAverage'); end
P = double(pc.Location);
if isempty(P), out = pc; return; end
v = floor((P - min(P, [], 1)) ./ step);
[~, ~, g] = unique(v, 'rows');
n = accumarray(g, 1);
L = [accumarray(g, P(:,1)), accumarray(g, P(:,2)), accumarray(g, P(:,3))] ./ n;
C = [];
if ~isempty(pc.Color)
  c = double(pc.Color);
  C = cast(round([accumarray(g, c(:,1)), accumarray(g, c(:,2)), accumarray(g, c(:,3))] ./ n), class(pc.Color));
end
out = pointCloud(cast(L, class(pc.Location)), 'Color', C);
end
