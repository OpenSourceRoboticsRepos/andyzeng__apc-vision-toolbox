function out = dlmread(varargin)
% Octave shim: MATLAB's dlmread errors when the requested range lies beyond the end of the
% file; Octave returns []. rgbd-utils/matlab/loadCalib.m relies on the error to stop reading.
out = builtin('dlmread', varargin{:});
if nargin >= 3 && isnumeric(varargin{3}) && numel(varargin{3}) == 4 && isempty(out)
  error('dlmread: range beyond end of file');
end
end
