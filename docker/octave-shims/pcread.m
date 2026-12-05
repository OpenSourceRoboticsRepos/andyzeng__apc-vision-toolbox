function pc = pcread(fname)
% Octave shim for MATLAB's pcread: PLY (ascii / binary_little_endian), vertex x,y,z (+ r,g,b).
fid = fopen(fname, 'r');
if fid < 0, error('pcread: cannot open %s', fname); end
fmt = ''; nv = 0; props = {}; types = {}; inVertex = false;
while true
  l = strtrim(fgetl(fid));
  if strncmp(l, 'format', 6), fmt = strtok(l(8:end));
  elseif strncmp(l, 'element', 7)
    t = strsplit(l); inVertex = strcmp(t{2}, 'vertex');
    if inVertex, nv = str2double(t{3}); end
  elseif strncmp(l, 'property', 8) && inVertex
    t = strsplit(l); types{end+1} = t{2}; props{end+1} = t{end};
  elseif strcmp(l, 'end_header'), break;
  end
end
sz = struct('float',4,'float32',4,'double',8,'float64',8,'uchar',1,'uint8',1,'char',1,'int8',1, ...
            'short',2,'int16',2,'ushort',2,'uint16',2,'int',4,'int32',4,'uint',4,'uint32',4);
cls = struct('float','single','float32','single','double','double','float64','double','uchar','uint8', ...
             'uint8','uint8','char','int8','int8','int8','short','int16','int16','int16','ushort','uint16', ...
             'uint16','uint16','int','int32','int32','int32','uint','uint32','uint32','uint32');
np = numel(props);
if strcmp(fmt, 'ascii')
  M = fscanf(fid, '%f', [np, nv]);
  cols = cell(1, np);
  for k = 1:np, cols{k} = cast(M(k,:)', cls.(types{k})); end
else
  stride = 0; for k = 1:np, stride = stride + sz.(types{k}); end
  raw = fread(fid, [stride, nv], 'uint8=>uint8');
  cols = cell(1, np); off = 0;
  for k = 1:np
    b = sz.(types{k});
    cols{k} = typecast(reshape(raw(off+1:off+b, :), [], 1), cls.(types{k}));
    off = off + b;
  end
end
fclose(fid);
ix = find(strcmp(props,'x')); iy = find(strcmp(props,'y')); iz = find(strcmp(props,'z'));
xyz = [cols{ix}, cols{iy}, cols{iz}];
ir = find(strcmp(props,'red')); ig = find(strcmp(props,'green')); ib = find(strcmp(props,'blue'));
if ~isempty(ir) && ~isempty(ig) && ~isempty(ib)
  pc = pointCloud(xyz, 'Color', [cols{ir}, cols{ig}, cols{ib}]);
else
  pc = pointCloud(xyz);
end
end
