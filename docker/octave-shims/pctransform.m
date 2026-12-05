function out = pctransform(pc, tform)
P = double(pc.Location); P = [P, ones(size(P,1),1)] * tform.T;
out = pointCloud(cast(P(:,1:3), class(pc.Location)), 'Color', pc.Color);
end
