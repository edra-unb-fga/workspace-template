#!/usr/bin/env bash
set -euo pipefail
# Application dependencies come after the costly pinned simulator layers.
apt-get update
apt-get install -y --no-install-recommends \
  ros-lyrical-generate-parameter-library libboost-dev libboost-python-dev libfmt-dev cmake g++ pkg-config \
  ros-lyrical-vision-msgs ros-lyrical-vision-msgs-rviz-plugins \
  ros-lyrical-tf2-ros ros-lyrical-tf2-geometry-msgs ros-lyrical-cv-bridge \
  python3-opencv python3-numpy python3-rosdep
rm -rf /var/lib/apt/lists/*
