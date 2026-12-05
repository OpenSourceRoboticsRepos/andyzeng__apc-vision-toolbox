function [indices, dists] = multiQueryKNNSearchImpl(ptCloud, points, K)
% Octave shim for MATLAB's internal vision function: K x M indices and squared distances
% of the K nearest neighbours in ptCloud of each row of points (kd-tree, nanoflann).
if nargin < 3, K = 1; end
[indices, dists] = knn_nanoflann(double(ptCloud.Location), double(points), K);
end
