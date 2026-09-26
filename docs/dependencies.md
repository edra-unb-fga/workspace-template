# Pinned baseline

| Input | Version | Immutable reference |
| --- | --- | --- |
| ROS base | Jazzy / Ubuntu 24.04, multiarchitecture OCI index | `ros:jazzy-ros-base-noble@sha256:c3706ef0a0aa45413c07803cf433602f543b22e45b4855f6fca955c2d8ecc4e8` |
| PX4 SITL and its Gazebo asset submodule | v1.17.0 | `d6f12ad1c4f70ad3230afd7d86e971421e02fef4` |
| `px4_msgs` | v1.17.0 | `86d8239e962f6939e05c3737784f60c02fa884db` |
| Micro XRCE-DDS Agent | v2.4.3 | `73622810d984349b80bbac0ef55fc0b694d62222` |
| Project Python tools | PyYAML, pytest, and their direct dependencies | Exact versions in `docker/requirements.txt` |

The Dockerfile verifies the PX4 checkout SHA. Other Git checkouts use full SHAs. PX4's setup script, Gazebo apt packages, and ROS apt packages still resolve transitive versions during a rebuild; retain the built image digest with a successful demonstration. Release CI records the GHCR digest after passing the full matrix and Offboard-loss test. A lock or apt snapshot is a future reproducibility improvement when the first verified baseline is available.
