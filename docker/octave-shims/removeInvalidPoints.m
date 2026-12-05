function [pc, idx] = removeInvalidPoints(pc)
idx = find(all(isfinite(pc.Location), 2));
if numel(idx) ~= pc.Count
  c = pc.Color; if ~isempty(c), c = c(idx,:); end
  pc = pointCloud(pc.Location(idx,:), 'Color', c);
end
end
