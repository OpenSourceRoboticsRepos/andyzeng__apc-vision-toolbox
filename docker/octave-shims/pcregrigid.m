function [tform, movingReg, rmse] = pcregrigid(moving, fixed, varargin)
% Octave shim for MATLAB's pcregrigid (R2016a semantics, as in the repo's pcregrigidGPU.m):
% point-to-point ICP with inlier-ratio rejection, optional extrapolation in transform space
% (Besl & McKay), stopping on mean translation/rotation change over the last 3 iterations.
% Returns tform (affine3d struct, row-vector convention) mapping moving -> fixed.
p = struct('metric','PointToPoint','extrapolate',false,'inlierratio',1.0,'maxiterations',20, ...
           'tolerance',[0.01 0.009],'initialtransform',affine3d(),'verbose',false);
for i = 1:2:numel(varargin), p.(lower(varargin{i})) = varargin{i+1}; end
if ~strcmpi(p.metric, 'PointToPoint'), error('pcregrigid shim: only PointToPoint'); end
A = double(moving.Location); A = A(all(isfinite(A),2),:);
B = double(fixed.Location);  B = B(all(isfinite(B),2),:);
nA = size(A,1);
if nA < 3 || size(B,1) < 3, error('pcregrigid: not enough points'); end
maxIt = p.maxiterations; tol = p.tolerance;
Rs = zeros(3,3,maxIt+1); Ts = zeros(3,maxIt+1);
qs = [ones(1,maxIt+1); zeros(6,maxIt+1)]; dq = zeros(7,maxIt+1);
dTheta = zeros(maxIt+1,1); Err = zeros(maxIt+1,1);
Rs(:,:,1) = p.initialtransform.T(1:3,1:3)'; Ts(:,1) = p.initialtransform.T(4,1:3)';
qs(:,1) = [r2q(Rs(:,:,1)); Ts(:,1)];
locA = rigid(A, Rs(:,:,1), Ts(:,1));
stopIt = maxIt;
upper = max(1, round(p.inlierratio(1)*nA));
for i = 1:maxIt
  [idxB, d] = knn_nanoflann(B, locA, 1);
  [~, s] = sort(d);
  keep = false(nA,1); keep(s(1:upper)) = true;
  iA = find(keep); iB = idxB(keep)'; id = d(keep);
  if numel(iA) < 3, error('pcregrigid: not enough inliers'); end
  if i == 1, Err(i) = sqrt(sum(id)/numel(id)); end
  [R, T] = p2p(locA(iA,:), B(iB,:));
  if any(isnan(T)) || any(isnan(R(:))), error('pcregrigid: singular'); end
  Rs(:,:,i+1) = R * Rs(:,:,i); Ts(:,i+1) = R * Ts(:,i) + T;
  locA = rigid(A, Rs(:,:,i+1), Ts(:,i+1));
  se = sum((locA(iA,:) - B(iB,:)).^2, 2);
  Err(i+1) = sqrt(sum(se)/numel(se));
  qs(:,i+1) = [r2q(Rs(:,:,i+1)); Ts(:,i+1)];
  if p.extrapolate
    dq(:,i+1) = qs(:,i+1) - qs(:,i);
    n1 = norm(dq(:,i)); n2 = norm(dq(:,i+1));
    dTheta(i+1) = (180/pi)*real(acos(dot(dq(:,i),dq(:,i+1))/(n1*n2)));
    if i > 2 && dTheta(i+1) < 10 && dTheta(i) < 10
      dv = extrap([0, -n2, -n1-n2], [Err(i+1), Err(i), Err(i-1)], 25*n2);
      if dv ~= 0
        q = qs(:,i+1) + dv * dq(:,i+1)/n2;
        q(1:4) = q(1:4)/norm(q(1:4));
        qs(:,i+1) = q; Rs(:,:,i+1) = q2r(q(1:4)); Ts(:,i+1) = q(5:7);
        locA = rigid(A, Rs(:,:,i+1), Ts(:,i+1));
      end
    end
  end
  dR = 0; dT = 0; c = 0;
  for k = max(i-2,1):i
    dR = dR + real(acos(min(1, dot(qs(1:4,k),qs(1:4,k+1))/(norm(qs(1:4,k))*norm(qs(1:4,k+1))))));
    dT = dT + norm(Ts(:,k)-Ts(:,k+1)); c = c + 1;
  end
  if p.verbose, fprintf('ICP iter %d: rmse %g dT %g dR %g\n', i, Err(i+1), dT/c, dR/c); end
  if dT/c <= tol(1) && dR/c <= tol(2), stopIt = i; break; end
end
R = Rs(:,:,stopIt+1)'; [U,~,V] = svd(R); R = U*V';
tform = affine3d([R, zeros(3,1); Ts(:,stopIt+1)', 1]);
rmse = Err(stopIt+1);
if nargout >= 2, movingReg = pctransform(moving, tform); end
end

function B = rigid(A, R, T)
B = A * R'; B = B + T(:)';
end

function [R, T] = p2p(p, q)
pm = mean(p,1); qm = mean(q,1);
C = (p - pm)' * (q - qm);
[U,~,V] = svd(C);
R = V*diag([1 1 sign(det(U*V'))])*U';
T = qm' - R*pm';
end

function q = r2q(R)
q = rotm2quat(R)';
end

function R = q2r(q)
q = q/norm(q); w = q(1); x = q(2); y = q(3); z = q(4);
R = [1-2*(y^2+z^2), 2*(x*y-z*w), 2*(x*z+y*w);
     2*(x*y+z*w), 1-2*(x^2+z^2), 2*(y*z-x*w);
     2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x^2+y^2)];
end

function dv = extrap(v, d, vmax)
p1 = polyfit(v,d,1); p2 = polyfit(v,d,2);
v1 = -p1(2)/p1(1); v2 = -p2(2)/(2*p2(1));
if (issorted([0 v2 v1 vmax]) || issorted([0 v2 vmax v1]))
  dv = v2;
elseif (issorted([0 v1 v2 vmax]) || issorted([0 v1 vmax v2]) || (v2 < 0 && issorted([0 v1 vmax])))
  dv = v1;
elseif (v1 > vmax && v2 > vmax)
  dv = vmax;
else
  dv = 0;
end
end
