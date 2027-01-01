# The two programs of a drone's computer that the core image does not have. Compose builds them there, once.

FROM ros:lyrical-ros-base-resolute@sha256:fcc6bb91c41241d25100fd7129cc3d290de08d43befef14f6fa091c7ff4bfed5 AS link-build
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    git libasio-dev libtinyxml2-dev && rm -rf /var/lib/apt/lists/*
# PX4 v1.18 needs Agent 2.4.x. These lines are the same as in docker/Dockerfile, and a test compares them.
RUN git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /opt/microxrce && \
    cd /opt/microxrce && git checkout a8653414cd039df90b6f4916be91f7443e6ab894 && \
    test "$(git rev-parse HEAD)" = a8653414cd039df90b6f4916be91f7443e6ab894 && \
    sed -i \
      -e 's/set(_fastcdr_tag 2\.2\.x)/set(_fastcdr_tag 04073a5edf29fc27715281a2e603ed8d941e0134)/' \
      -e 's/set(_fastdds_tag 2\.14\.x)/set(_fastdds_tag 31319a188b5f7c3b08813bfc7fd75ad8b5f842ea)/' \
      -e 's/set(_foonathan_memory_tag v0\.7-3)/set(_foonathan_memory_tag 0f0775770fd1c506fa9c5ad566bd6ba59659db66)/' \
      CMakeLists.txt && \
    grep -q 'set(_fastcdr_tag 04073a5edf29fc27715281a2e603ed8d941e0134)' CMakeLists.txt && \
    grep -q 'set(_fastdds_tag 31319a188b5f7c3b08813bfc7fd75ad8b5f842ea)' CMakeLists.txt && \
    grep -q 'set(_foonathan_memory_tag 0f0775770fd1c506fa9c5ad566bd6ba59659db66)' CMakeLists.txt && \
    jobs=$(nproc) && if ((jobs > 4)); then jobs=4; fi && \
    export CMAKE_BUILD_PARALLEL_LEVEL="$jobs" && \
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=/opt/microxrce-install \
      -DUAGENT_SUPERBUILD=ON -DUAGENT_USE_SYSTEM_FASTDDS=OFF -DUAGENT_USE_SYSTEM_FASTCDR=OFF \
      -DUAGENT_LOGGER_PROFILE=OFF -DUAGENT_P2P_PROFILE=OFF && \
    cmake --build build -j"$jobs" && cmake --install build && \
    cp /opt/microxrce/LICENSE /opt/microxrce-install/LICENSE && \
    printf '#!/usr/bin/env bash\nexport LD_LIBRARY_PATH="/opt/microxrce-install/lib"\nexec /opt/microxrce-install/bin/MicroXRCEAgent "$@"\n' > /usr/local/bin/MicroXRCEAgent && \
    chmod +x /usr/local/bin/MicroXRCEAgent && \
    cd / && rm -rf /opt/microxrce && \
    ldd_out="$(LD_LIBRARY_PATH=/opt/microxrce-install/lib ldd /opt/microxrce-install/bin/MicroXRCEAgent)" && \
    ! grep -q 'not found' <<<"$ldd_out"

# MicroXRCEAgent: carries PX4's messages between the serial port and ROS.
FROM ros:lyrical-ros-base-resolute@sha256:fcc6bb91c41241d25100fd7129cc3d290de08d43befef14f6fa091c7ff4bfed5 AS link
COPY --from=link-build /opt/microxrce-install /opt/microxrce-install
COPY --from=link-build /usr/local/bin/MicroXRCEAgent /usr/local/bin/MicroXRCEAgent
ENTRYPOINT ["MicroXRCEAgent"]

# camera_ros: publishes the pictures of a Raspberry Pi camera.
FROM ros:lyrical-ros-base-resolute@sha256:fcc6bb91c41241d25100fd7129cc3d290de08d43befef14f6fa091c7ff4bfed5 AS camera
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-lyrical-camera-ros && rm -rf /var/lib/apt/lists/*
