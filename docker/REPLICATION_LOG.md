---
venue: ICRA
year: 2017
repo: andyzeng__apc-vision-toolbox
url: https://github.com/andyzeng/apc-vision-toolbox
commit: 451602b
paper: Multi-view self-supervised deep learning for 6D pose estimation in the Amazon Picking Challenge
languages: MATLAB (run with GNU Octave 8.4), C++/CUDA (not built)
ros: none (upstream ROS 1 packages not used)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/demo.m, docker/knn_nanoflann.cc, docker/octave-shims/*.m (16 shims)
base_image: ubuntu:24.04
gpu_required: "no"
data: "bundled (data/sample/scene-0000: 15 RGB-D views of shelf bin B, pre-computed FCN masks; object/bin PLY models)"
demo: "upstream quick-start mdemo.m in headless Octave: multi-view segmented cloud, 3D background subtraction, PCA + 2x ICP -> 6D poses of 4 objects; poses checked against masked depth (3D) and masks (2D), overlay PNG"
run_command: docker build --progress=plain -t osrr/andyzeng__apc-vision-toolbox:demo . && docker run --rm --name osrr_apcvision -v $PWD/out:/out osrr/andyzeng__apc-vision-toolbox:demo
result: success
result_detail: "4/4 objects posed in 7.7 s (CPU); median 3D distance of observed points to posed model 1.8-3.1 mm, 68-97% of mask pixels covered by projected model; overlay visually correct; 3 cm perturbation control -> 12-20 mm, FAIL; RESULT: PASS"
fixes: MATLAB Computer Vision/Robotics toolbox functions re-implemented as Octave shims (pointCloud, pcread, pcwrite, pcregrigid, pcdownsample, pcdenoise, pcmerge, pctransform, multiQueryKNNSearchImpl via nanoflann oct-file, affine3d, vrrotvec2mat, rotm2quat, histcounts, rosmessage); dlmread shim that errors past EOF (Octave returns [] -> infinite loop in loadCalib.m); mdemo.m evaluated up to its MATLAB-only visualization (insertText/imshow), own overlay instead
image_size: 1.66 GB
build_minutes: 1.5
work_minutes: 45
date: "2026-12-04"
---

## Summary

The paper's vision system = FCN segmentation (Marvin, CUDA 7.5/cuDNN 5) + model-fitting 6D pose estimation in MATLAB. The deep-learning part cannot be run (no training per brief; the released segmentation weights `weights_shelf.marvin`/`weights_tote.marvin` return HTTP 403), but the repository's own quick-start (`mdemo.m`) runs the full pose-estimation stage on a bundled sample scene with pre-computed FCN segmentation masks. That stage was replicated in GNU Octave 8.4 in Docker (CPU), with the MATLAB toolbox functions it uses re-implemented as small shims; upstream files are untouched. All four objects in the sample scene (shelf bin B) get 6D poses that agree with the observations to ~2-3 mm median, and the overlay on frame 8 looks correct.

## Repository

- `ros-packages/catkin_ws/src/pose_estimation/src/` - MATLAB pose estimation: `mdemo.m` (quick start), `getObjectPose.m` (mask thresholding, multi-view segmented cloud, background subtraction vs. pre-scanned bin, k-means instances, PCA denoising, 2x ICP), `pcregrigidGPU.m`/`KNNSearch.cu` (GPU ICP via MATLAB Parallel Toolbox), ROS service wrappers (Robotics System Toolbox). 39 object models + 13 bin models (PLY, 146 MB).
- `rgbd-utils/matlab` (scene loading, calibration, hole filling, scene cloud), `vis-utils` (overlay).
- `ros-packages/.../marvin_convnet`, `realsense_camera` - ROS 1 C++/CUDA nodes; `convnet-training/` - Marvin FCN training; `evaluation/` - benchmark error script (needs the 5.8 GB 'Shelf & Tote' benchmark).
- Uses MATLAB Computer Vision Toolbox (`pointCloud`, `pcread`, `pcregrigid`, `pcdownsample`, `pcdenoise`, `pcmerge`, internal `multiQueryKNNSearchImpl`), Statistics (`pca`, `kmeans`), Signal (`findpeaks`), Robotics (`rosmessage`, `rotm2quat`), Simulink 3D (`vrrotvec2mat`).

## Steps

1. Read README/code. Quick start = `mdemo.m` with `useGPU = false`, sample scene with bundled masks. Checked downloads: Marvin weights 403 (FCN inference impossible), benchmark.zip 5.8 GB (> 2 GB limit). Decided: Octave + shims for the pose-estimation stage.
2. `Dockerfile` on ubuntu:24.04: `octave`, `octave-dev`, `octave-statistics` (1.6.3, provides `pca`/`kmeans`), `octave-signal` (`findpeaks`), `octave-image`, `libnanoflann-dev`; builds `docker/knn_nanoflann.cc` with `mkoctfile` (k-NN with squared distances, same K x M layout as MATLAB's `multiQueryKNNSearchImpl`). Build 1m20s.
3. Probed Octave behaviour: `histcounts`, `rotm2quat` missing; `dlmread` with a range past EOF returns `[]` instead of erroring -> `loadCalib.m`'s `while true ... try dlmread ... catch break` would loop forever -> `dlmread` shim calling `builtin('dlmread')` and erroring on empty ranged reads.
4. Wrote shims in `docker/octave-shims/`: `pointCloud` (struct with Location/Color/Count/X|Y|ZLimits), `pcread`/`pcwrite` (binary/ascii PLY), `pcregrigid` (port of the point-to-point ICP with inlier ratio, extrapolation and tolerance logic shown in the repo's `pcregrigidGPU.m`, CPU kd-tree), `pcdownsample` gridAverage, `pcdenoise` (k-NN mean distance, mean+1 std), `pcmerge`, `pctransform`, `removeInvalidPoints`, `affine3d`, `vrrotvec2mat`, `rotm2quat`, `histcounts`, `rosmessage` (struct).
5. `docker/demo.m` evals the text of `mdemo.m` up to `[Visualization]` (the rest uses MATLAB-only `insertText`/`imshow`), then parses `results/*.result.txt` and checks each pose: (a) masked depth points of all 15 views in world frame, restricted to the object's vicinity, vs. posed model: median distance < 10 mm; (b) fraction of thresholded-mask pixels covered by the projected model silhouette > 0.6; writes `/out/pose_overlay_frame8.png`.
6. First run worked at once (7.5 s). My first 2D metric (fraction of projected model points on the mask) gave 0.2-0.5 although the overlay was visibly correct (the thresholded FCN masks are sparse) -> switched to mask coverage by the filled silhouette: 0.68-0.97.
7. Negative control `DEMO_PERTURB_M=0.03` (3 cm translation offset): median 3D 12-20 mm, coverage drops (0.26/0.32 for the book/stems) -> FAIL as expected. Final image rebuilt without mounts; default run PASS, exit 0.

## Result

```
    [Processing] Loading scene RGB-D data
    [Processing] Loading pre-scanned object models
    [Processing] Loading pre-scanned empty tote and shelf bins
    [Processing] Loading scene point clouds
    [Pose Estimation] creativity_chenille_stems: 0.720106
    [Pose Estimation] i_am_a_bunny_book: 0.740728
    [Pose Estimation] kleenex_tissue_box: 0.713323
    [Pose Estimation] laugh_out_loud_joke_book: 0.722177
[demo] pose estimation finished in 7.7 s
[demo] 4 result files in ../../../../../data/sample/scene-0000/results
[demo] object                           conf  t_world [m]                  q_world (x,y,z,w)                      med3D_mm   p90_mm     in2D
[demo] creativity_chenille_stems      0.7201    1.6872  -0.0847   1.0233    0.0514   0.0211  -0.0513   0.9971     2.70     6.77    0.680 ok
[demo] i_am_a_bunny_book              0.7407    1.6398   0.1054   1.0849   -0.6502  -0.4495  -0.3353   0.5126     1.78     4.22    0.768 ok
[demo] kleenex_tissue_box             0.7133    1.8380   0.0221   1.0913    0.5420   0.4108   0.5089   0.5277     3.08    14.85    0.968 ok
[demo] laugh_out_loud_joke_book       0.7222    1.5830  -0.1331   1.1030   -0.4727  -0.4443  -0.5393   0.5369     2.00     6.74    0.727 ok
[demo] wrote /out/pose_overlay_frame8.png and /out/results/
[demo] RESULT: PASS
```

The overlay (`/out/pose_overlay_frame8.png`) shows the tissue box, the two books leaning on the bin walls and the chenille stems at the bottom, each covered by its posed model.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/andyzeng__apc-vision-toolbox.git
cd andyzeng__apc-vision-toolbox
docker build --progress=plain -t osrr/andyzeng__apc-vision-toolbox:demo .
docker run --rm --name osrr_apcvision -v $PWD/out:/out osrr/andyzeng__apc-vision-toolbox:demo
# negative control (must print RESULT: FAIL, exit 1):
docker run --rm --name osrr_apcvision -e DEMO_PERTURB_M=0.03 osrr/andyzeng__apc-vision-toolbox:demo
```
Build log: `/data/ecervera/replication_scratch/andyzeng__apc-vision-toolbox/build.log`. Files in `/out` are root-owned.

## Limitations / notes

- Only the model-fitting stage is replicated; segmentation masks are the bundled pre-computed FCN outputs. FCN inference is blocked (released Marvin weights: HTTP 403; Marvin targets CUDA 7.5/cuDNN 5, would need porting for an RTX 3090). FCN training out of scope (no training).
- Runs in Octave with toolbox re-implementations, not MATLAB: `pcregrigid`, `pcdenoise`, `pcdownsample` follow MATLAB's documented/ported semantics but are not bit-identical; no MATLAB reference output exists for the sample scene, so the check is consistency with the observation (no ground-truth pose for this scene in the repo).
- CPU only; the upstream GPU ICP path (`useGPU`, `KNNSearch.cu` via MATLAB `parallel.gpu.CUDAKernel`) is MATLAB-specific and not exercised. ROS services (MATLAB Robotics toolbox, ROS 1) not used.
- Benchmark evaluation (`evaluation/getError.m`, paper's Table numbers) not run: requires the 5.8 GB 'Shelf & Tote' benchmark (> 2 GB limit).
