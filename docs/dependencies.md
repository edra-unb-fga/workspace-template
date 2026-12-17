# Pinned baseline

| Input | Version | Immutable reference |
| --- | --- | --- |
| ROS base | Jazzy / Ubuntu 24.04, multiarchitecture OCI index | `ros:jazzy-ros-base-noble@sha256:c3706ef0a0aa45413c07803cf433602f543b22e45b4855f6fca955c2d8ecc4e8` |
| PX4 SITL and its Gazebo asset submodule | v1.17.0 | `d6f12ad1c4f70ad3230afd7d86e971421e02fef4` |
| `px4_msgs` | v1.17.0 | `86d8239e962f6939e05c3737784f60c02fa884db` |
| Micro XRCE-DDS Agent | v2.4.3 | `73622810d984349b80bbac0ef55fc0b694d62222` |
| BehaviorTree.ROS2 | pinned official wrappers/execution server | `6c6aa078ee7bc52fec98984bed4964556abf5beb` |
| Project Python tools | PyYAML, pytest, and their direct dependencies | Exact versions in `docker/requirements.txt` |

The Dockerfile verifies the PX4 checkout SHA. Other Git checkouts use full SHAs. PX4's setup script, Gazebo apt packages, and ROS apt packages still resolve transitive versions during a rebuild; retain the built image digest with a successful demonstration. Both [Dockerfile](../docker/Dockerfile) and [Dockerfile.arm64](../docker/Dockerfile.arm64) run [check-bt-version.sh](../docker/check-bt-version.sh) during the application build so `ros-jazzy-behaviortree-cpp` is verified to match the qualified `4.10.*` or `4.11.*` minor series (`4.10.0` in local cached base images, `4.11.0` in current Jazzy apt builds) rather than drifting silently across breaking major/minor bumps. Release CI records the GHCR digest after passing the full matrix and Offboard-loss test. The Python vision/inference inputs are locked, but apt transitive packages are not snapshotted. An apt snapshot remains a future reproducibility improvement; an old source checkout alone cannot reproduce every transitive binary version.

`docker/patches/bt-lifecycle.patch` ensures the executor calls its completion hook after
exceptions, exposes `stopAndJoin()` to cancel/join `TreeExecutionServer`'s worker thread
safely before derived-executor teardown (and from its destructor), and corrects action-client state across repeated goals. This permits bounded
flight recovery and land/rearm/takeoff sequences. Upstream source remains pinned; review
the patch when changing that pin rather than silently applying it to a new revision.

## Dependency selection policy

Prefer the latest stable application release that passes our build, ABI and runtime
checks; then pin the qualified version. Do not track mutable `latest` tags. Before an
upgrade, check upstream requirements and run the affected integration tests. Record
the date and evidence for exceptions here. ROS/PX4 releases remain a coordinated,
qualified baseline rather than independently moving to their newest release.

Checked on 2026-10-01: OpenCV 5.0.0, NumPy 2.5.3 and PyYAML 6.0.3
are current stable releases. Pytest 9.1.1 was tried: Jazzy's `launch_testing`
plugin fails at startup because its `pytest_pycollect_makemodule(path, parent)`
hook uses the removed `path` argument. We retain pytest 8.4.2, the latest 8.x
release, so the distro's ROS testing plugins remain usable.
`setuptools` is pinned to 79.0.1, the newest stable
release satisfying `colcon-core`'s explicit `<80` requirement. PX4's upstream
setup otherwise installs 84.0.0 and leaves a dependency conflict. The project
requirements restore the compatible version before any application colcon build.

The Agent is intentionally 2.4.3: PX4 v1.17’s XRCE client uses the 2.x protocol,
and its [versioned compatibility guide](https://docs.px4.io/v1.17/en/middleware/uxrce_dds#micro-xrce-dds-agent-installation)
identifies Agent 3.x as incompatible and lists 2.4.3 for Jazzy’s DDS libraries.
Jazzy/Harmonic remain the requested, qualified platform baseline; switching ROS
distribution or Gazebo major requires a coordinated compatibility experiment.
`px4_msgs` must match the PX4 firmware definitions, so it is upgraded with PX4.
Distro OpenCV 4 stays with native Gazebo/PX4 processes because those binaries
were built against that ABI; the project’s Python vision path uses rebuilt OpenCV 5.

## Python vision stack qualification

The reference uses OpenCV Python 5.0.0 (`opencv-python-headless==5.0.0.93`) and
NumPy 2.5.3. Merely installing that wheel with Jazzy's binary `cv_bridge` is insufficient:
its NumPy extension was built for 1.x, and native OpenCV 4 and Python OpenCV 5 use different
type codes. Both failures were reproduced locally.

The image builds minimal native OpenCV 5.0.0 at commit
`40738fb16ceddb5fb3fea747585f7ce6abb0605b` and the Jazzy-compatible `cv_bridge` 4.1.0
source at `f5b738d9694f0cee5904440d03912fc249943f8a`, against NumPy 2 headers. The tracked
compatibility patch selects OpenCV 5, uses C++17 and replaces removed C headers. Color,
PNG and floating depth round trips are enforced by `test_vision_abi.py`.

Gazebo/PX4 components that use native OpenCV 4 retain their distro libraries and run in
separate processes from the OpenCV 5 perception nodes. Do not load both native OpenCV
majors into one process or pass C++ Mat objects across them. ROS messages are the boundary.
The active Python perception environment uses NumPy 2; the apt-managed NumPy package can
remain on disk as a distro dependency, but Python resolves the qualified pinned wheel.

## Gazebo vendor isolation

ROS Jazzy's `setup.bash` prepends `/opt/ros/jazzy/opt/gz_*_vendor/lib` and vendor
`GZ_CONFIG_PATH` entries ahead of the OS-installed Gazebo Harmonic binaries. If `apt`
upgrades system `gz-sim8`/`gz-transport13` in a fresh build ahead of ROS's vendor build,
running `gz` or `px4` with ROS vendor paths first fails with symbol and version mismatches.
`tools/bin/gz-env` and `tools/bin/gz` strip ROS `gz_*_vendor` / `sdformat_vendor` entries
from `LD_LIBRARY_PATH` and set `GZ_CONFIG_PATH=/usr/share/gz` for Gazebo CLI tools,
`gz sim`, and PX4 SITL while keeping ROS vendor libraries intact for `ros_gz_bridge` and RViz.
