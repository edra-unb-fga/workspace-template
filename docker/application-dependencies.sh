#!/usr/bin/env bash
set -euo pipefail
# Core application dependencies (no Gazebo, PX4, or RViz GUI packages).
apt-get update
apt-get install -y --no-install-recommends \
  ros-lyrical-generate-parameter-library libboost-dev libboost-python-dev libfmt-dev cmake g++ pkg-config \
  ros-lyrical-vision-msgs ros-lyrical-visualization-msgs ros-lyrical-diagnostic-msgs ros-lyrical-rosbag2 \
  ros-lyrical-tf2-ros ros-lyrical-tf2-geometry-msgs ros-lyrical-cv-bridge \
  python3-opencv python3-numpy python3-rosdep
rm -rf /var/lib/apt/lists/*
