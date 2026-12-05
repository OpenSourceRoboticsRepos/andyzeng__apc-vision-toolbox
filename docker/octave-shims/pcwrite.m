function pcwrite(pc, fname, varargin)
% Octave shim for MATLAB's pcwrite (binary little-endian PLY, xyz float + optional rgb uchar).
[~, ~, ext] = fileparts(fname); if isempty(ext), fname = [fname '.ply']; end
xyz = single(pc.Location); n = size(xyz,1); hasC = ~isempty(pc.Color);
fid = fopen(fname, 'w');
fprintf(fid, 'ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n', n);
if hasC, fprintf(fid, 'property uchar red\nproperty uchar green\nproperty uchar blue\n'); end
fprintf(fid, 'end_header\n');
B = reshape(typecast(reshape(xyz', [], 1), 'uint8'), 12, n);
if hasC, B = [B; uint8(pc.Color')]; end
fwrite(fid, B(:), 'uint8'); fclose(fid);
end
