# Multi-stage split Dockerfile:
#   --target core : multi-arch (amd64, arm64) ROS 2 application runtime (no PX4/Gazebo/RViz/Agent)
#   --target sim  : Gazebo Jetty + PX4 v1.18.0 SITL + Micro-XRCE-DDS Agent + bridges + RViz2
#                   (published for amd64; CI also builds it on arm64 to fly it)
# Note: core stages precede sim stages so --target core works on both BuildKit and classic builders.

FROM ros:lyrical-ros-base-resolute@sha256:fcc6bb91c41241d25100fd7129cc3d290de08d43befef14f6fa091c7ff4bfed5 AS core-base
ARG TARGETARCH
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive RUNS_IN_DOCKER=true
RUN apt-get update && apt-get install -y --no-install-recommends \
    git python3-pip python3-colcon-common-extensions ros-lyrical-behaviortree-cpp ros-lyrical-sensor-msgs librsvg2-bin \
    && rm -rf /var/lib/apt/lists/*
RUN mkdir -p /opt/reference/src && git clone https://github.com/PX4/px4_msgs.git /opt/reference/src/px4_msgs && \
    cd /opt/reference/src/px4_msgs && git checkout df266a085bee25557883dd387efcaee2d837f39c && \
    test "$(git rev-parse HEAD)" = df266a085bee25557883dd387efcaee2d837f39c
RUN source /opt/ros/lyrical/setup.bash && cd /opt/reference && \
    colcon build --packages-select px4_msgs --symlink-install --event-handlers console_direct+
COPY docker/application-dependencies.sh docker/bt-source.sh /tmp/reference-build/
COPY docker/patches /tmp/reference-build/patches
RUN bash /tmp/reference-build/application-dependencies.sh && \
    bash /tmp/reference-build/bt-source.sh /opt/reference/vendor/BehaviorTree.ROS2 && \
    source /opt/ros/lyrical/setup.bash && cd /opt/reference && \
    colcon build --base-paths vendor/BehaviorTree.ROS2 --build-base vendor-build --install-base vendor-install --event-handlers console_direct+
COPY docker/requirements.txt docker/requirements-core.txt docker/constraints.txt docker/check-bt-version.sh /opt/reference/docker/
# Without PIP_IGNORE_INSTALLED for the second file: ONNX Runtime takes the distribution's NumPy, not one of its own.
RUN PIP_IGNORE_INSTALLED=1 python3 -m pip install --break-system-packages --no-cache-dir -r /opt/reference/docker/requirements.txt -c /opt/reference/docker/constraints.txt && \
    python3 -m pip install --break-system-packages --no-cache-dir -r /opt/reference/docker/requirements-core.txt -c /opt/reference/docker/constraints.txt && \
    bash /opt/reference/docker/check-bt-version.sh

FROM core-base AS core
COPY src/flight_interfaces /opt/reference/src/flight_interfaces
COPY src/target_interfaces /opt/reference/src/target_interfaces
COPY src/mission_executor /opt/reference/src/mission_executor
COPY src/downstream_example /opt/reference/src/downstream_example
RUN source /opt/ros/lyrical/setup.bash && source /opt/reference/install/setup.bash && source /opt/reference/vendor-install/setup.bash && cd /opt/reference && \
    colcon build --base-paths src --packages-select flight_interfaces target_interfaces mission_executor downstream_example --symlink-install --event-handlers console_direct+
COPY src/px4_flight_adapter /opt/reference/src/px4_flight_adapter
COPY src/reference_missions /opt/reference/src/reference_missions
COPY src/node_tools /opt/reference/src/node_tools
COPY src/camera_tools /opt/reference/src/camera_tools
COPY src/aruco_perception /opt/reference/src/aruco_perception
COPY src/pad_perception /opt/reference/src/pad_perception
COPY src/target_map /opt/reference/src/target_map
RUN source /opt/ros/lyrical/setup.bash && source /opt/reference/install/setup.bash && source /opt/reference/vendor-install/setup.bash && cd /opt/reference && \
    colcon build --base-paths src --packages-select px4_flight_adapter reference_missions node_tools camera_tools aruco_perception pad_perception target_map --symlink-install --event-handlers console_direct+
COPY scenarios /opt/reference/scenarios
COPY vehicles /opt/reference/vehicles
COPY profiles /opt/reference/profiles
COPY tests/conftest.py /opt/reference/tests/
COPY tests/platform /opt/reference/tests/platform
COPY tests/reference /opt/reference/tests/reference
COPY LICENSE /opt/reference/LICENSE
COPY pytest.ini /opt/reference/pytest.ini
COPY docs/dependencies.md /opt/reference/docs/dependencies.md
COPY docker/pins.json docker/env.sh docker/entrypoint-core.sh /opt/reference/docker/
COPY tools/detection_errors.py /opt/reference/tools/
COPY tools/inside.sh tools/yamlio.py tools/edra_pytest.py tools/packages.py tools/platform_meta.py tools/scenario.py tools/drawing.py tools/px4_settings.py tools/run_mission.py tools/verify.py tools/failsafe.py tools/flight_report.py tools/round_trip.py tools/flight_trial.py tools/land_now.py tools/record_flight.py tools/aruco_probe.py tools/evaluate_aruco.py tools/camera_trace.py /opt/reference/tools/
RUN chmod +x /opt/reference/docker/entrypoint-core.sh /opt/reference/docker/check-bt-version.sh /opt/reference/tools/inside.sh
ENV EDRA_SERVICE=core
ENV PIP_CONSTRAINT=/opt/reference/docker/constraints.txt
ARG EDRA_VERSION=dev
ARG EDRA_REVISION=0000000000000000000000000000000000000000
LABEL org.edra.platform.release="${EDRA_VERSION}+${EDRA_REVISION}" \
      org.edra.platform.service="core" \
      org.opencontainers.image.version="${EDRA_VERSION}" \
      org.opencontainers.image.revision="${EDRA_REVISION}"
RUN python3 -c 'import json, os, subprocess, sys; from pathlib import Path; sys.path.insert(0, "/opt/reference/tools"); import platform_meta as m; pkgs = {p: subprocess.check_output(["dpkg-query", "-W", "-f=${Version}", p], text=True).strip() for p in m.CORE_ABI_APT_PACKAGES}; data = {"schema": m.PLATFORM_META_SCHEMA, "version": os.environ["EDRA_VERSION"], "commit": os.environ["EDRA_REVISION"], "release_id": m.format_release_id(os.environ["EDRA_VERSION"], os.environ["EDRA_REVISION"]), "service": "core", "abi_packages": pkgs}; m.validate_platform_meta(data); Path(m.PLATFORM_META_PATH).write_text(json.dumps(data, sort_keys=True, indent=2) + "\n", encoding="utf-8")'
WORKDIR /opt/reference
ENTRYPOINT ["/opt/reference/docker/entrypoint-core.sh"]

FROM ros:lyrical-ros-base-resolute@sha256:fcc6bb91c41241d25100fd7129cc3d290de08d43befef14f6fa091c7ff4bfed5 AS sim-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive RUNS_IN_DOCKER=true
RUN apt-get update && apt-get install -y --no-install-recommends git curl ca-certificates gnupg python3-pip python3-colcon-common-extensions \
    ros-lyrical-rviz2 ros-lyrical-ros-gz-bridge ros-lyrical-vision-msgs-rviz-plugins ros-lyrical-rosbag2 ros-lyrical-sensor-msgs \
    python3-opencv python3-numpy librsvg2-bin libasio-dev libtinyxml2-dev procps && rm -rf /var/lib/apt/lists/*

FROM sim-base AS sim-px4
# PX4's ubuntu.sh still defaults to Gazebo Harmonic, so skip its sim tools and install OSRF Gazebo Jetty explicitly.
# OSRF has no gz-jetty on arm64, so name the parts of it that are used; both architectures have these.
RUN curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(. /etc/os-release && echo "$VERSION_CODENAME") main" > /etc/apt/sources.list.d/gazebo-stable.list && \
    apt-get update && apt-get install -y --no-install-recommends \
      bc dmidecode gz-jetty-sim gz-jetty-sim-cli gz-jetty-sim-python gz-jetty-transport-cli libunwind-dev cppzmq-dev \
      gstreamer1.0-plugins-bad gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly gstreamer1.0-libav \
      libeigen3-dev libgstreamer-plugins-base1.0-dev libimage-exiftool-perl libopencv-dev libxml2-utils pkg-config protobuf-compiler && \
    rm -rf /var/lib/apt/lists/*
# Ubuntu's apt-installed NumPy has no pip RECORD; PX4's setup script otherwise tries to uninstall it.
# Build, allowlist-retain runtime artifacts, prune source/build intermediates, and verify symlinks/ldd in one layer.
RUN git clone --filter=blob:none --no-checkout https://github.com/PX4/PX4-Autopilot.git /opt/px4 && \
    cd /opt/px4 && git checkout 935addf1d6bec6e955b155494a52e7eb4b750eb3 && \
    git submodule update --init --recursive && test "$(git rev-parse HEAD)" = 935addf1d6bec6e955b155494a52e7eb4b750eb3 && \
    PIP_IGNORE_INSTALLED=1 PIP_NO_CACHE_DIR=1 bash Tools/setup/ubuntu.sh --no-nuttx --no-sim-tools && \
    rm -rf /var/lib/apt/lists/* && \
    jobs=$(nproc) && if ((jobs > 4)); then jobs=4; fi && \
    make px4_sitl_default -j"$jobs" && \
    mkdir -p /opt/px4-stage/build/px4_sitl_default/src/modules/simulation/gz_plugins /opt/px4-stage/Tools/simulation/gz && \
    mv /opt/px4/build/px4_sitl_default/bin /opt/px4/build/px4_sitl_default/etc /opt/px4/build/px4_sitl_default/rootfs /opt/px4-stage/build/px4_sitl_default/ && \
    mv /opt/px4/build/px4_sitl_default/src/modules/simulation/gz_plugins/*.so /opt/px4-stage/build/px4_sitl_default/src/modules/simulation/gz_plugins/ && \
    mv /opt/px4/Tools/simulation/gz/models /opt/px4/Tools/simulation/gz/worlds /opt/px4/Tools/simulation/gz/server.config /opt/px4-stage/Tools/simulation/gz/ && \
    mv /opt/px4/LICENSE /opt/px4-stage/ && \
    cd / && rm -rf /opt/px4 && mv /opt/px4-stage /opt/px4 && \
    broken="$(find /opt/px4 -xtype l)" && test -z "$broken" && \
    ldd_out="$(ldd /opt/px4/build/px4_sitl_default/bin/px4 /opt/px4/build/px4_sitl_default/src/modules/simulation/gz_plugins/*.so)" && \
    ! grep -q 'not found' <<<"$ldd_out"

FROM sim-px4 AS sim-agent
# PX4 v1.18 SITL still builds XRCE client v2.x, which requires Agent 2.4.x.
# Build Agent 2.4.x with its bundled FastDDS 2.x/FastCDR into an isolated prefix so ROS 2 Lyrical's FastDDS 3.x is never shadowed.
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

FROM sim-agent AS sim
COPY docker/requirements.txt docker/constraints.txt /opt/reference/docker/
RUN PIP_IGNORE_INSTALLED=1 python3 -m pip install --break-system-packages --no-cache-dir -r /opt/reference/docker/requirements.txt -c /opt/reference/docker/constraints.txt
COPY src/reference_sim /opt/reference/src/reference_sim
COPY src/reference_bringup /opt/reference/src/reference_bringup
RUN source /opt/ros/lyrical/setup.bash && cd /opt/reference && \
    colcon build --base-paths src --packages-select reference_sim reference_bringup --symlink-install --event-handlers console_direct+
COPY scenarios /opt/reference/scenarios
COPY profiles /opt/reference/profiles
COPY vehicles /opt/reference/vehicles
COPY tests/conftest.py /opt/reference/tests/
COPY tests/platform/test_bridge.py tests/platform/test_gz_env.py tests/platform/test_px4_settings.py tests/platform/test_sim_assets.py /opt/reference/tests/platform/
COPY tests/reference/test_reference_assets.py /opt/reference/tests/reference/
COPY LICENSE /opt/reference/LICENSE
COPY pytest.ini /opt/reference/pytest.ini
COPY docker/pins.json docker/env.sh docker/entrypoint-sim.sh /opt/reference/docker/
COPY tools/inside.sh tools/yamlio.py tools/edra_pytest.py tools/packages.py tools/platform_meta.py tools/prepare_sim.py tools/px4_settings.py tools/bridge.py tools/verify.py tools/scenario.py tools/drawing.py /opt/reference/tools/
COPY tools/bin /opt/reference/tools/bin
RUN chmod +x /opt/reference/docker/entrypoint-sim.sh /opt/reference/tools/inside.sh /opt/reference/tools/bin/gz /opt/reference/tools/bin/gz-env
ENV EDRA_SERVICE=sim
ENV PIP_CONSTRAINT=/opt/reference/docker/constraints.txt
ARG EDRA_VERSION=dev
ARG EDRA_REVISION=0000000000000000000000000000000000000000
LABEL org.edra.platform.release="${EDRA_VERSION}+${EDRA_REVISION}" \
      org.edra.platform.service="sim" \
      org.opencontainers.image.version="${EDRA_VERSION}" \
      org.opencontainers.image.revision="${EDRA_REVISION}"
RUN python3 -c 'import hashlib, json, os, subprocess, sys; from pathlib import Path; sys.path.insert(0, "/opt/reference/tools"); import platform_meta as m; pkgs = {p: subprocess.check_output(["dpkg-query", "-W", "-f=${Version}", p], text=True).strip() for p in m.SIM_ABI_APT_PACKAGES}; data = {"schema": m.PLATFORM_META_SCHEMA, "version": os.environ["EDRA_VERSION"], "commit": os.environ["EDRA_REVISION"], "release_id": m.format_release_id(os.environ["EDRA_VERSION"], os.environ["EDRA_REVISION"]), "service": "sim", "abi_packages": pkgs, "px4_binary_sha256": hashlib.sha256(Path("/opt/px4/build/px4_sitl_default/bin/px4").read_bytes()).hexdigest()}; m.validate_platform_meta(data); Path(m.PLATFORM_META_PATH).write_text(json.dumps(data, sort_keys=True, indent=2) + "\n", encoding="utf-8")'
WORKDIR /opt/reference
ENTRYPOINT ["/opt/reference/docker/entrypoint-sim.sh"]
