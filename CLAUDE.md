# CLAUDE.md

## What this is
MIT-Princeton vision toolbox for the Amazon Picking Challenge 2016 (Zeng et al., "Multi-view
Self-supervised Deep Learning for 6D Pose Estimation in the Amazon Picking Challenge", ICRA 2017).
Pipeline: RGB-D frames from 15 (shelf) / 18 (tote) calibrated views -> FCN segmentation (Marvin,
CUDA) -> per-object multi-view segmented point cloud -> 3D background subtraction against a
pre-scanned empty bin -> PCA initialisation -> 2x ICP against a pre-scanned object model ->
6D pose + confidence.

## Layout
- `ros-packages/catkin_ws/src/pose_estimation/src/` - MATLAB pose estimation (the paper's model
  fitting). `mdemo.m` = quick-start on `data/sample/scene-0000` using bundled pre-computed FCN masks;
  `getObjectPose.m` main algorithm; `denoisePointCloud.m`, `getObjectMasks.m`,
  `getSegmentedPointCloud.m`; `pcregrigidGPU.m` + `KNNSearch.cu` = GPU ICP (MATLAB Parallel Toolbox);
  `startService.m`/`serviceCallback.m` = ROS service (MATLAB Robotics System Toolbox).
  `models/objects/*.ply` (39 objects), `models/bins/*.ply` (12 shelf bins + tote).
- `rgbd-utils/matlab/` - scene loading, calibration, depth hole filling, scene point cloud.
- `vis-utils/` - overlay drawing (MATLAB-only `insertText`/`insertShape`).
- `ros-packages/.../marvin_convnet`, `realsense_camera` - C++/CUDA ROS 1 nodes (FCN inference, sensor).
- `convnet-training/` - Marvin FCN training (out of scope: no training is run).
- `evaluation/` - `getError.m` on the 'Shelf & Tote' benchmark (5.8 GB download) with `predictions.mat`.
- `data/sample/` - one shelf scene (bin B, 4 objects, 15 views, masks) + calibration.

## Build / run (upstream)
MATLAB 2015b+ with Computer Vision, Statistics, Signal, Image and Robotics System toolboxes;
`cd ros-packages/catkin_ws/src/pose_estimation/src; mdemo`. FCN: CUDA 7.5 + cuDNN 5 + ROS 1.

## Docker (replication)
`Dockerfile` (Ubuntu 24.04, GNU Octave 8.4 + statistics/signal/image packages, CPU only) runs the
pose-estimation part of `mdemo.m` unmodified in Octave:
```
docker build --progress=plain -t osrr/andyzeng__apc-vision-toolbox:demo .
docker run --rm --name osrr_apcvision -v $PWD/out:/out osrr/andyzeng__apc-vision-toolbox:demo
```
- `docker/octave-shims/` - Octave re-implementations of the MATLAB toolbox functions used:
  `pointCloud` (struct), `pcread`/`pcwrite` (PLY), `pcregrigid` (port of the ICP in
  `pcregrigidGPU.m`), `pcdownsample` (gridAverage), `pcdenoise`, `pcmerge`, `pctransform`,
  `removeInvalidPoints`, `multiQueryKNNSearchImpl`, `affine3d`, `vrrotvec2mat`, `rotm2quat`,
  `histcounts`, `rosmessage` (struct), and `dlmread` (errors past EOF like MATLAB, which
  `loadCalib.m` relies on to terminate).
- `docker/knn_nanoflann.cc` - kd-tree k-NN oct-file (nanoflann), built in the image.
- `docker/demo.m` - evals `mdemo.m` up to its visualization block, then checks every predicted pose
  (median 3D distance of masked depth points to the posed model < 10 mm; >60 % of mask pixels
  covered by projected silhouette) and writes `/out/pose_overlay_frame8.png` + `/out/results/`.
  `DEMO_PERTURB_M=0.03` shifts the poses as a negative control (must FAIL).
- `docker/run_demo.sh` - entry point; prints `[demo] RESULT: PASS|FAIL`.
Not covered: FCN inference (released Marvin weights return HTTP 403; Marvin needs CUDA 7.5/cuDNN 5),
ROS services, GPU ICP, benchmark evaluation (5.8 GB).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/andyzeng__apc-vision-toolbox:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/andyzeng__apc-vision-toolbox:demo osrr/andyzeng__apc-vision-toolbox:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
