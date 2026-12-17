FROM ros:jazzy-ros-base-noble@sha256:c3706ef0a0aa45413c07803cf433602f543b22e45b4855f6fca955c2d8ecc4e8
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive RUNS_IN_DOCKER=true
RUN apt-get update && apt-get install -y --no-install-recommends git curl ca-certificates python3-pip python3-colcon-common-extensions \
    ros-jazzy-rviz2 ros-jazzy-ros-gz-bridge ros-jazzy-rosbag2 ros-jazzy-behaviortree-cpp ros-jazzy-sensor-msgs \
    libasio-dev libtinyxml2-dev && rm -rf /var/lib/apt/lists/*
RUN git clone --filter=blob:none --no-checkout https://github.com/PX4/PX4-Autopilot.git /opt/px4 && \
    cd /opt/px4 && git checkout d6f12ad1c4f70ad3230afd7d86e971421e02fef4 && \
    git submodule update --init --recursive && test "$(git rev-parse HEAD)" = d6f12ad1c4f70ad3230afd7d86e971421e02fef4
# Ubuntu's apt-installed NumPy has no pip RECORD; PX4's setup script otherwise tries to uninstall it.
RUN cd /opt/px4 && PIP_IGNORE_INSTALLED=1 bash Tools/setup/ubuntu.sh --no-nuttx && \
    jobs=$(nproc) && if ((jobs > 4)); then jobs=4; fi && \
    make px4_sitl_default -j"$jobs"
RUN git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /opt/microxrce && \
    cd /opt/microxrce && git checkout 73622810d984349b80bbac0ef55fc0b694d62222 && \
    source /opt/ros/jazzy/setup.bash && \
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DUAGENT_SUPERBUILD=OFF \
      -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON \
      -DUAGENT_LOGGER_PROFILE=OFF -DUAGENT_P2P_PROFILE=OFF && \
    jobs=$(nproc) && if ((jobs > 4)); then jobs=4; fi && \
    cmake --build build -j"$jobs" && cmake --install build
RUN mkdir -p /opt/reference/src && git clone https://github.com/PX4/px4_msgs.git /opt/reference/src/px4_msgs && \
    cd /opt/reference/src/px4_msgs && git checkout 86d8239e962f6939e05c3737784f60c02fa884db
RUN source /opt/ros/jazzy/setup.bash && cd /opt/reference && \
    colcon build --packages-select px4_msgs --symlink-install --event-handlers console_direct+
COPY docker/application-dependencies.sh docker/bt-source.sh /tmp/reference-build/
COPY docker/patches /tmp/reference-build/patches
COPY docker/vision-requirements.txt docker/vision-source.sh /tmp/reference-build/
RUN bash /tmp/reference-build/application-dependencies.sh && \
    PIP_IGNORE_INSTALLED=1 python3 -m pip install --break-system-packages --no-cache-dir -r /tmp/reference-build/vision-requirements.txt 'setuptools==79.0.1' && \
    bash /tmp/reference-build/vision-source.sh && \
    bash /tmp/reference-build/bt-source.sh /opt/reference/vendor/BehaviorTree.ROS2 && \
    source /opt/ros/jazzy/setup.bash && cd /opt/reference && \
    colcon build --base-paths vendor/BehaviorTree.ROS2 --build-base vendor-build --install-base vendor-install --event-handlers console_direct+
COPY docker/requirements.txt docker/vision-requirements.txt docker/check-bt-version.sh /opt/reference/docker/
RUN PIP_IGNORE_INSTALLED=1 python3 -m pip install --break-system-packages --no-cache-dir -r /opt/reference/docker/requirements.txt && \
    bash /opt/reference/docker/check-bt-version.sh
COPY src/flight_interfaces /opt/reference/src/flight_interfaces
COPY src/mission_executor /opt/reference/src/mission_executor
COPY src/downstream_example /opt/reference/src/downstream_example
RUN source /opt/ros/jazzy/setup.bash && source /opt/reference/install/setup.bash && source /opt/reference/vendor-install/setup.bash && source /opt/reference/vision-install/setup.bash && cd /opt/reference && \
    colcon build --base-paths src --packages-select flight_interfaces mission_executor downstream_example --symlink-install --event-handlers console_direct+
COPY src/px4_flight_adapter /opt/reference/src/px4_flight_adapter
COPY src/reference_missions /opt/reference/src/reference_missions
COPY src/reference_sim /opt/reference/src/reference_sim
COPY src/camera_tools /opt/reference/src/camera_tools
COPY src/aruco_perception /opt/reference/src/aruco_perception
COPY src/reference_bringup /opt/reference/src/reference_bringup
RUN source /opt/ros/jazzy/setup.bash && source /opt/reference/install/setup.bash && source /opt/reference/vendor-install/setup.bash && source /opt/reference/vision-install/setup.bash && cd /opt/reference && \
    colcon build --base-paths src --packages-select px4_flight_adapter reference_missions reference_sim camera_tools aruco_perception reference_bringup --symlink-install --event-handlers console_direct+
COPY . /opt/reference/
RUN chmod +x /opt/reference/docker/entrypoint.sh /opt/reference/docker/check-bt-version.sh /opt/reference/tools/bin/gz /opt/reference/tools/bin/gz-env
WORKDIR /opt/reference
ENTRYPOINT ["/opt/reference/docker/entrypoint.sh"]
