function t = affine3d(T)
% Octave shim for MATLAB's affine3d (row-vector convention: [x y z 1] * T).
if nargin < 1, T = eye(4); end
t.T = T; t.Dimensionality = 3;
end
