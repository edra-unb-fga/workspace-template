# Pinned baseline

[Use docker/pins.json](../docker/pins.json) as the single machine-readable pin manifest
(schema 1). Update it together with the build inputs and this record. Repository tests
check the pins against the multi-stage [Dockerfile](../docker/Dockerfile), the BehaviorTree scripts, and the Python files.
Both targets (`--target core` and `--target sim`) install [docker/requirements.txt](../docker/requirements.txt) with
[docker/constraints.txt](../docker/constraints.txt) and export `PIP_CONSTRAINT=/opt/reference/docker/constraints.txt`
to pin transitive dependencies, keep any selected NumPy wheel compatible with the distribution's NumPy 2.x ABI,
and keep `setuptools==79.0.1` for `colcon-core` compatibility.
A constraint alone does not install NumPy.

| Input | Version | Immutable reference |
| --- | --- | --- |
| ROS base | Lyrical / Ubuntu 26.04, multiarchitecture OCI index | `ros:lyrical-ros-base-resolute@sha256:2c189bf7c3778598c7e3146caaad8a5bef6c68a35994656ba1374248e8bab65f` |
| Static checks | Python 3.14 slim / Debian trixie, multiarchitecture OCI index | `python:3.14-slim-trixie@sha256:f184ac0582d6fbb935f7398493e0e2dc0a378afb0ee0ce9fe9cf42529e419f76` |
| PX4 SITL and its Gazebo asset submodule | v1.18.0 | `935addf1d6bec6e955b155494a52e7eb4b750eb3` |
| `px4_msgs` | v1.18.0 | `df266a085bee25557883dd387efcaee2d837f39c` |
| Micro XRCE-DDS Agent | 2.4.x (`v2.4.3` + MTU/CVE backports) | `a8653414cd039df90b6f4916be91f7443e6ab894` |
| Micro XRCE-DDS Agent superbuild dependencies | Fast-CDR `2.2.x` / Fast-DDS `2.14.x` / foonathan `v0.7-3` | `04073a5edf29fc27715281a2e603ed8d941e0134`, `31319a188b5f7c3b08813bfc7fd75ad8b5f842ea`, `0f0775770fd1c506fa9c5ad566bd6ba59659db66` |
| BehaviorTree.ROS2 | pinned official wrappers/execution server | `6c6aa078ee7bc52fec98984bed4964556abf5beb` |
| Project Python tools | Python 3.14 | `PyYAML==6.0.3`, `pytest==9.0.2`, `setuptools==79.0.1` |
| Python constraints | Transitive dependencies, NumPy ABI, and setuptools cap | `iniconfig==2.3.1`, `packaging==26.4`, `pluggy==1.7.0`, `Pygments==2.21.0`, `numpy>=2.3.5,<3`, `setuptools==79.0.1` |

The standalone [tools image](../docker/tools/Dockerfile) and hosted checks share a
[hashed wheel lock](../docker/tools/requirements.txt) for Python 3.12 and 3.14.
Regenerate it from `requirements.in` using the command in its header, then verify
both Linux architectures. Ruff 0.14.10 and clang-format 21.1.8 run alongside
[actionlint 1.7.12 and ShellCheck v0.11.0](../docker/tools/binaries.json).
Verify each upstream archive against the release checksums before updating the
manifest. ShellCheck's GPL and source notice are in `/opt/edra-tools/LICENSES/`.
Changes to this record trigger Docker CI because the core image copies it.

The multi-stage [Dockerfile](../docker/Dockerfile) builds two isolated targets from the pinned ROS base: `--target core` (multi-architecture `amd64` + `arm64`, containing only `px4_msgs`, `BehaviorTree.ROS2`, and the 7 ROS application packages with zero `/opt/px4`, Gazebo, RViz, `MicroXRCEAgent`, `reference_sim`, or `reference_bringup`) and `--target sim` (`amd64` only, containing PX4 SITL, Micro XRCE-DDS Agent, Gazebo Jetty, `ros_gz_bridge`, `rviz2`, `reference_sim`, and `reference_bringup`). It verifies the PX4, Micro XRCE-DDS Agent (plus superbuild Fast-CDR/Fast-DDS/foonathan dependency tags), and `px4_msgs` checkout SHAs. Other Git checkouts also use full SHAs. PX4's setup script, OSRF Gazebo Jetty apt packages, and ROS apt packages still resolve transitive versions during a rebuild; retain the built image digests with a successful demonstration. The `--target core` stage runs [check-bt-version.sh](../docker/check-bt-version.sh) during the application build so `ros-lyrical-behaviortree-cpp` is verified to match the qualified `4.10.*` or `4.11.*` minor series (`4.11.1` in current Lyrical apt builds) rather than drifting silently across breaking major/minor bumps. Release CI records both `core` and `sim` GHCR `RepoDigests` after passing the full matrix, native ARM64 `core` checks, and Offboard-loss test. An apt snapshot remains a future reproducibility improvement; an old source checkout alone cannot reproduce every transitive binary version.

`docker/patches/bt-lifecycle.patch` ensures the executor calls its completion hook after
exceptions, exposes `stopAndJoin()` to cancel/join `TreeExecutionServer`'s worker thread
safely before derived-executor teardown (and from its destructor), and corrects action-client state across repeated goals. This permits bounded
flight recovery and land/rearm/takeoff sequences. Upstream source remains pinned; review
the patch when changing that pin rather than silently applying it to a new revision.

## XRCE Agent send order

The Offboard heartbeat, position goal and arm command share one numbered best-effort
stream to PX4. In the pinned Agent, one reader thread can take message N from the
stream, pause, then queue it for transmission after another thread has queued N+1.
PX4 silently discards N. If N was the arm command, PX4 never sees it and sends no
answer. The flight adapter reports `ARM_NOT_ANSWERED` and does not repeat the command.

[`agent-send-order.patch`](../docker/patches/agent-send-order.patch) serializes removal
from the stream through insertion into the server queue for each session. This covers
DATA and numbered STATUS replies. A writer waiting for reliable stream space holds
no send-order lock. The change prevents this source of reordering. Best-effort
delivery can still lose messages.

**The Agent on a real drone's companion computer needs this fix too.** The `sim`
build applies it after verifying the pin. The `core` image contains no Agent.
Upstream [`master` at 5590884](https://github.com/eProsima/Micro-XRCE-DDS-Agent/blob/559088425736aaed5f835234e3668bb9c9fe7619/src/cpp/processor/Processor.cpp)
still separates dequeue and enqueue. Remove the patch once a compatible pinned
Agent preserves this order and passes concurrent publication and flight checks.

## Dependency selection policy

Prefer the latest stable application release that passes our build, ABI and runtime
checks; then pin the qualified version. Do not track mutable `latest` tags. Before an
upgrade, check upstream requirements and run the affected integration tests. Record
the date and evidence for exceptions here. ROS/PX4 releases remain a coordinated,
qualified baseline rather than independently moving to their newest release.

Checked on 2026-12-17 (Issue #48 migration): Ubuntu 26.04 (`resolute`) / ROS 2 Lyrical
ships Python 3.14.4, GCC 15.2.0, distro `python3-opencv` 4.10.0 (with `cv2.aruco`),
`python3-numpy` 2.3.5 (with PyPI NumPy 2.x also ABI-compatible), `ros-lyrical-cv-bridge`
4.1.0, `ros-lyrical-behaviortree-cpp` 4.11.1, and `ros-lyrical-launch-testing` 3.9.8
which works cleanly with `pytest==9.0.2`. `setuptools` remains pinned to `79.0.1`,
the newest stable release satisfying `colcon-core`'s explicit `<80` requirement,
because PX4's upstream setup installs `setuptools<=81.0.0`. The project requirements
restore the compatible version before any application colcon build.

PX4 v1.18.0 SITL (`default.px4board`) enables `CONFIG_MODULES_UXRCE_DDS_CLIENT=y`
without `CONFIG_UXRCE_DDS_CLIENT_USE_DDS_V3`, so its XRCE client still speaks the 2.x
protocol and requires Micro XRCE-DDS Agent `2.4.x` (Agent `3.x` is incompatible with
`< v3.0.0` clients). Because ROS 2 Lyrical ships FastDDS `3.6.2` (`ros-lyrical-fastdds`),
Agent `2.4.x` is built with `-DUAGENT_SUPERBUILD=ON` (bundled FastDDS 2.14 / FastCDR 2.2 / foonathan memory, pinned to full SHAs in `docker/Dockerfile`)
into an isolated prefix `/opt/microxrce-install`, with `/usr/local/bin/MicroXRCEAgent`
setting `LD_LIBRARY_PATH=/opt/microxrce-install/lib` solely for the Agent process.
ROS 2 Lyrical nodes (`rclcpp`, `rclpy`, `mission_executor`) continue to link exclusively
against `/opt/ros/lyrical/lib` FastDDS 3.x without library shadowing.

PX4's `Tools/setup/ubuntu.sh` still defaults to Gazebo Harmonic, so `docker/Dockerfile`
runs it with `--no-nuttx --no-sim-tools` and explicitly installs OSRF `gz-jetty`
(`libgz-sim10-dev`) from the OSRF `resolute main` repository before building `px4_sitl_default`.
`px4_msgs` `v1.18.0` matches PX4 v1.18.0 firmware definitions, including the
`VehicleStatus` version bump from `_v1` to `_v4` (`/fmu/out/vehicle_status_v4`) and
PX4's `mono_cam` sensor rename from `imager` to `camera`.

## Python vision stack qualification

Ubuntu 26.04 and ROS 2 Lyrical natively ship compatible NumPy 2 ABI packages:
`python3-opencv` (`4.10.0+dfsg-7ubuntu5`, including `cv2.aruco`), `python3-numpy`
(`1:2.3.5+ds-3ubuntu1`, yielding identical `numpy 2.3.5` across both `amd64` and `arm64` `--target core` containers, while `--target sim` installs PX4's Python requirements alongside `numpy >= 2.3.5,<3`),
and binary `ros-lyrical-cv-bridge` (`4.1.0-3resolute.*`). The legacy Jazzy OpenCV 5
and `cv_bridge` source rebuild scripts and patches have been removed.

Color (`rgb8`/`bgr8`), compressed PNG, floating-point depth (`32FC1`), and `cv2.aruco`
(`DICT_4X4_50` marker generate, `CvBridge` round trip, and `ArucoDetector.detectMarkers`) are enforced by `tests/platform/test_vision_abi.py`. On the desktop
image, a throwaway `--rm` smoke test also confirmed `cp314` wheel compatibility for
`ai-edge-litert==2.5.0` and `ncnn==1.0.20261020` (both package imports and actual tensor inference) alongside distro OpenCV 4.10 and
`ros-lyrical-cv-bridge` without any NumPy downgrade or ABI conflict (tracked for
synthetic reference-pad detection in [issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31)).

## Gazebo vendor isolation

ROS Lyrical's `setup.bash` prepends `/opt/ros/lyrical/opt/gz_*_vendor/lib` and vendor
`GZ_CONFIG_PATH` entries ahead of the OS-installed OSRF Gazebo Jetty binaries. If `apt`
upgrades system `gz-sim10`/`gz-transport15` in a fresh build ahead of ROS's vendor build,
running `gz` or `px4` with ROS vendor paths first can fail with symbol and version mismatches.
`tools/bin/gz-env` and `tools/bin/gz` strip ROS `gz_*_vendor` / `sdformat_vendor` entries
from `LD_LIBRARY_PATH` and set `GZ_CONFIG_PATH=/usr/share/gz` for Gazebo CLI tools,
`gz sim`, and PX4 SITL while keeping ROS vendor libraries intact for `ros_gz_bridge` and RViz.
