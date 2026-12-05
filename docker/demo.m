% Headless driver for the upstream quick-start demo (pose_estimation/src/mdemo.m), GNU Octave.
% 1) runs the processing part of mdemo.m verbatim (everything before its MATLAB-only
%    visualization: loads scene + calibration, object/bin models, fills depth holes, builds the
%    scene point cloud, aligns the empty-bin model with ICP, then getObjectPose per object:
%    mask thresholding, multi-view segmented cloud, 3D background subtraction, PCA + 2x ICP);
% 2) reads the written results/*.result.txt and checks each predicted 6D pose against the
%    observation: median 3D distance of the masked depth points of all 15 views to the posed
%    model, and fraction of segmentation-mask pixels covered by the projected model silhouette;
% 3) writes an overlay image of the posed models on frame 8 to /out (if mounted).
warning('off', 'all');
pkg load statistics; pkg load signal; pkg load image;
srcDir = '/opt/apc/ros-packages/catkin_ws/src/pose_estimation/src';
cd(srcDir);
t0 = tic;
txt = fileread('mdemo.m');
cut = strfind(txt, 'fprintf(''    [Visualization]');
eval(txt(1:cut(1)-1));
fprintf('[demo] pose estimation finished in %.1f s\n', toc(t0));

% ---- check the predictions ----
resDir = fullfile(scenePath, 'results');
rf = dir(fullfile(resDir, '*.result.txt'));
fprintf('[demo] %d result files in %s\n', numel(rf), resDir);
allOk = numel(rf) == numel(unique(sceneData.objects));
K = sceneData.colorK;
perturb = str2double(getenv('DEMO_PERTURB_M')); if isnan(perturb), perturb = 0; end
perturb = perturb * [1; -1; 1] / sqrt(3);
if any(perturb), fprintf('[demo] negative control: predicted translations shifted by %.3f m\n', norm(perturb)); end
canvas = double(sceneData.colorFrames{8});
cols = [255 0 0; 0 255 0; 0 128 255; 255 255 0; 255 0 255; 0 255 255];
fprintf('[demo] %-28s %8s  %-28s %-38s %8s %8s %8s\n', 'object', 'conf', 't_world [m]', 'q_world (x,y,z,w)', 'med3D_mm', 'p90_mm', 'in2D');
for r = 1:numel(rf)
  f = fullfile(resDir, rf(r).name);
  nm = strtok(rf(r).name, '.');
  t = dlmread(f, '\t', [1,0,1,2]);
  q = dlmread(f, '\t', [4,0,4,3]);
  conf = dlmread(f, '\t', [28,0,28,0]);
  Pw = eye(4); Pw(1:3,4) = t'; Pw(1:3,1:3) = quat2rot([q(4), q(1:3)]);
  Pw(1:3,4) = Pw(1:3,4) + perturb;  % negative control (DEMO_PERTURB_M), default 0
  model = double(pcread(fullfile(modelsPath, [nm '.ply'])).Location');
  model = model(:, 1:max(1,floor(size(model,2)/20000)):end);
  mw = Pw(1:3,1:3)*model + Pw(1:3,4);
  % observed object points: masked depth of all views, world frame, with bg removed by bounds
  thr = dlmread(fullfile(scenePath, 'masks', [nm '.thresh.txt']));
  mf = dir(fullfile(scenePath, 'masks', sprintf('*.%s.mask.png', nm)));
  obs = []; in2D = []; 
  for fi = 1:numel(sceneData.colorFrames)
    m = double(imread(fullfile(scenePath, 'masks', mf(fi).name)))/65535 > thr;
    D = sceneData.depthFrames{fi} .* m;
    [px, py] = meshgrid(1:640, 1:480);
    v = find(D > 0.1 & D < 1);
    cp = [(px(v)-K(1,3)).*D(v)/K(1,1), (py(v)-K(2,3)).*D(v)/K(2,2), D(v)]';
    E = sceneData.extCam2World{fi};
    obs = [obs, E(1:3,1:3)*cp + E(1:3,4)];
    % 2D: fraction of projected model points that fall on the (dilated) mask
    Ec = inv(E); mc = Ec(1:3,1:3)*mw + Ec(1:3,4);
    u = round(mc(1,:)*K(1,1)./mc(3,:) + K(1,3)); w = round(mc(2,:)*K(2,2)./mc(3,:) + K(2,3));
    ok = u >= 1 & u <= 640 & w >= 1 & w <= 480 & mc(3,:) > 0;
    % 2D: fraction of the thresholded segmentation-mask pixels covered by the silhouette of
    % the projected posed model (projected points, closed and hole-filled)
    sil = false(480, 640); sil(sub2ind([480 640], w(ok), u(ok))) = true;
    sil = imfill(imclose(imdilate(sil, strel('square', 3)), strel('square', 7)), 'holes');
    if nnz(m) > 50, in2D(end+1) = nnz(sil & m) / nnz(m); end
    if fi == 8
      c = cols(mod(r-1, size(cols,1))+1, :);
      for ch = 1:3
        tmp = canvas(:,:,ch); ii = sub2ind([480 640], w(ok), u(ok));
        tmp(ii) = 0.4*tmp(ii) + 0.6*c(ch); canvas(:,:,ch) = tmp;
      end
    end
  end
  % 3D: distance of each observed point to the posed model (robust: median and 90th pct.)
  % restrict observations to the vicinity of the predicted object (other objects can leak
  % into a mask), i.e. within 10 cm of the posed model's centroid
  ctr = mean(mw, 2);
  obs = obs(:, sqrt(sum((obs - ctr).^2, 1)) < 0.10 + max(range(mw, 2))/2);
  [~, d2] = knn_nanoflann(mw', obs', 1);
  d = sqrt(d2) * 1000;
  med3 = median(d); p90 = prctile(d, 90); s2 = mean(in2D);
  okObj = conf > 0 && med3 < 10 && s2 > 0.6;
  allOk = allOk && okObj; tern = {'BAD','ok'};
  fprintf('[demo] %-28s %8.4f  %8.4f %8.4f %8.4f  %8.4f %8.4f %8.4f %8.4f %8.2f %8.2f %8.3f %s\n', nm, conf, t, q, med3, p90, s2, tern{okObj+1});
end
if exist('/out', 'dir')
  imwrite(uint8(canvas), '/out/pose_overlay_frame8.png');
  system(sprintf('cp -r %s /out/ 2>/dev/null', resDir));
  fprintf('[demo] wrote /out/pose_overlay_frame8.png and /out/results/\n');
end
if allOk, fprintf('[demo] RESULT: PASS\n'); else, fprintf('[demo] RESULT: FAIL\n'); exit(1); end

