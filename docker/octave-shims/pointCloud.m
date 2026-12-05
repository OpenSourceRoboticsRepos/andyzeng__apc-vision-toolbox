function pc = pointCloud(xyz, varargin)
% Octave shim for MATLAB's pointCloud object (struct with the properties the toolbox uses).
pc.Location = xyz;
pc.Color = [];
pc.Normal = [];
for i = 1:2:numel(varargin)
  switch lower(varargin{i})
    case 'color', pc.Color = varargin{i+1};
    case 'normal', pc.Normal = varargin{i+1};
  end
end
pc.Count = size(xyz,1);
if isempty(xyz)
  pc.XLimits = []; pc.YLimits = []; pc.ZLimits = [];
else
  pc.XLimits = double([min(xyz(:,1)) max(xyz(:,1))]);
  pc.YLimits = double([min(xyz(:,2)) max(xyz(:,2))]);
  pc.ZLimits = double([min(xyz(:,3)) max(xyz(:,3))]);
end
end
