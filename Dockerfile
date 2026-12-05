# Replication image for "Multi-view Self-supervised Deep Learning for 6D Pose Estimation
# in the Amazon Picking Challenge" (Zeng et al., ICRA 2017), andyzeng/apc-vision-toolbox.
#
# Runs the repository's MATLAB quick-start demo (ros-packages/.../pose_estimation/src/mdemo.m:
# multi-view 6D pose estimation on data/sample/scene-0000 from the bundled, pre-computed FCN
# segmentation masks) with GNU Octave 8.4 on CPU. The MATLAB Computer Vision / Robotics toolbox
# functions the code relies on (pointCloud, pcread, pcregrigid, pcdownsample, pcdenoise,
# pcmerge, multiQueryKNNSearchImpl, rosmessage, ...) are re-implemented in docker/octave-shims
# (nearest neighbours via a nanoflann kd-tree oct-file, docker/knn_nanoflann.cc).
# Upstream files are not modified; the demo runs on a copy of the repo inside the image.
#
# Build:
#   docker build --progress=plain -t osrr/andyzeng__apc-vision-toolbox:demo .
# Run (prints the predicted 6D poses, checks them against the segmentation, ends with
# "[demo] RESULT: PASS|FAIL"; mount /out to get the result files and an overlay image):
#   docker run --rm --name osrr_apcvision -v $PWD/out:/out osrr/andyzeng__apc-vision-toolbox:demo
# Interactive Octave:
#   docker run --rm -it osrr/andyzeng__apc-vision-toolbox:demo octave-cli
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        octave octave-dev octave-statistics octave-signal octave-image \
        libnanoflann-dev g++ make \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/apc
COPY . /opt/apc
RUN cd /opt/apc/docker/octave-shims && mkoctfile -O3 -o knn_nanoflann.oct ../knn_nanoflann.cc \
    && chmod +x /opt/apc/docker/run_demo.sh
CMD ["/opt/apc/docker/run_demo.sh"]
