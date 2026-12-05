function [out, inl, outl] = pcdenoise(pc, varargin)
% Octave shim for MATLAB's pcdenoise: drop points whose mean distance to their k nearest
% neighbours exceeds mean + Threshold*std (defaults k=4, Threshold=1).
k = 4; thr = 1.0;
for i = 1:2:numel(varargin)
  switch lower(varargin{i})
    case 'numneighbors', k = varargin{i+1};
    case 'threshold', thr = varargin{i+1};
  end
end
P = double(pc.Location);
[~, d2] = knn_nanoflann(P, P, k+1);
md = mean(sqrt(d2(2:end,:)), 1)';
inl = find(md <= mean(md) + thr*std(md));
outl = setdiff((1:size(P,1))', inl);
C = pc.Color; if ~isempty(C), C = C(inl,:); end
out = pointCloud(pc.Location(inl,:), 'Color', C);
end
