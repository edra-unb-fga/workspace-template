#!/usr/bin/env bash
set -euo pipefail
# OpenCV's C++ and Python type codes changed in 5. Build the bridge against 5 too.
git clone https://github.com/opencv/opencv.git /opt/reference/vendor/opencv
git -C /opt/reference/vendor/opencv checkout 40738fb16ceddb5fb3fea747585f7ce6abb0605b
cmake -S /opt/reference/vendor/opencv -B /tmp/opencv5-build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/opencv5 \
  -DBUILD_LIST=core,imgproc,imgcodecs -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF \
  -DBUILD_EXAMPLES=OFF -DBUILD_opencv_python3=OFF -DBUILD_opencv_apps=OFF \
  -DWITH_IPP=OFF -DWITH_OPENCL=OFF -DWITH_FFMPEG=OFF -DWITH_V4L=OFF
jobs=$(nproc)
if ((jobs > 4)); then jobs=4; fi
cmake --build /tmp/opencv5-build -j"$jobs"
cmake --install /tmp/opencv5-build
printf '%s\n' /opt/opencv5/lib > /etc/ld.so.conf.d/reference-opencv5.conf
ldconfig
git clone https://github.com/ros-perception/vision_opencv.git /opt/reference/vendor/vision_opencv
git -C /opt/reference/vendor/vision_opencv checkout f5b738d9694f0cee5904440d03912fc249943f8a
git -C /opt/reference/vendor/vision_opencv apply "$(dirname "$0")/patches/cv-bridge-opencv5.patch"
# ROS environment hooks intentionally read unset variables.
set +u
source /opt/ros/jazzy/setup.bash
set -u
cd /opt/reference
colcon build --base-paths vendor/vision_opencv/cv_bridge --build-base vision-build \
  --install-base vision-install --cmake-args -DOpenCV_DIR=/opt/opencv5/lib/cmake/opencv5 -DCMAKE_BUILD_TYPE=Release
rm -rf /tmp/opencv5-build
