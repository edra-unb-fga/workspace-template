#!/usr/bin/env bash
set -euo pipefail
# Application dependencies come after the costly pinned simulator layers.
apt-get update
apt-get install -y --no-install-recommends \
  ros-jazzy-generate-parameter-library libboost-dev libboost-python-dev libfmt-dev cmake g++ pkg-config \
  ros-jazzy-vision-msgs ros-jazzy-vision-msgs-rviz-plugins \
  ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs ros-jazzy-cv-bridge \
  python3-rosdep
rm -rf /var/lib/apt/lists/*
