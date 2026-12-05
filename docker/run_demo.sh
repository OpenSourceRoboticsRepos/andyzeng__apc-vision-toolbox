#!/bin/bash
# Runs the upstream MATLAB pose-estimation quick-start (mdemo.m) headless in GNU Octave,
# then checks the predicted poses (docker/demo.m). Env: DEMO_PERTURB_M=<m> negative control.
cd /opt/apc
rm -rf /opt/apc/data/sample/scene-0000/results
exec octave-cli --no-gui --path /opt/apc/docker/octave-shims /opt/apc/docker/demo.m
