function [n, edges] = histcounts(x, edges)
% Octave shim for MATLAB's histcounts(x, edges): bins [e_k, e_k+1), last bin closed.
x = x(:); edges = edges(:)';
if numel(edges) < 2, n = zeros(1, max(numel(edges)-1, 0)); return; end
n = zeros(1, numel(edges)-1);
for k = 1:numel(edges)-1
  if k < numel(edges)-1
    n(k) = sum(x >= edges(k) & x < edges(k+1));
  else
    n(k) = sum(x >= edges(k) & x <= edges(k+1));
  end
end
end
