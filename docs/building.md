# Build and develop locally

The desktop image is built from the pinned ROS base, PX4 source, PX4 Gazebo assets, `px4_msgs`, and XRCE Agent in [`docker/Dockerfile`](../docker/Dockerfile). It does not require a prebuilt EDRA image from GHCR or host ROS/PX4 packages. Build from the repository root:

```bash
tools/demo build
# Equivalent with visible BuildKit output: docker compose --progress plain build edra
# Without Compose: docker build -f docker/Dockerfile -t edra-reference:local .
```

The first build is large. Docker's [layer cache](https://docs.docker.com/build/cache/) is the progressive build mechanism currently supported: the expensive pinned PX4, Agent, and `px4_msgs` stages precede `COPY . /opt/edra/`. Editing project source invalidates the final copy and colcon layer, while unchanged earlier layers remain cached. `.dockerignore` excludes documentation and Compose files from the image build context, so editing those alone does not rebuild colcon. This is a cached **image rebuild**, not a live bind-mounted colcon workspace or a separate image for each ROS package. The local test host also lacks Buildx, so its `docker build` uses Docker's legacy builder; other hosts may use BuildKit with `--progress plain`. [Docker's build documentation](https://docs.docker.com/reference/cli/docker/compose/build/) explains Compose rebuild options.

For the current development loop:

```bash
tools/demo down
tools/demo build
tools/demo up x500_down --dri
# Try a different scenario by replacing x500_down with x500_front, x500_depth, or x500.
# Try a different supported world by adding --world aruco.
tools/demo test
tools/demo verify
tools/demo down
```

Use `tools/demo gui x500_down --dri` instead of `up` when inspecting Gazebo and RViz. `--dri` is optional and requires `/dev/dri` on the host. The [scenario guide](scenarios.md) covers camera contracts. A source edit needs a rebuilt image and restarted container; changing only `.runtime/scenario.json` selection needs a restart but no image rebuild. For a deliberately fresh build without Docker's cache, use `docker compose build --no-cache edra`; this recompiles PX4 and is usually unnecessary. Keep the [dependency pins](dependencies.md) and record the built image digest when comparing results.

## Graphics hardware

Gazebo and RViz use a GPU at **run time**. Their existing source-built image does not need a separate CUDA build. On this Intel desktop, `tools/demo gui x500_down --dri` adds [`compose.dri.yaml`](../compose.dri.yaml), which maps `/dev/dri` into the container. This raised the observed GUI simulation rate from about 0.14× to about 1.0× real time and fixed RViz rendering. [Docker Compose device mappings](https://docs.docker.com/reference/compose-file/services/#devices) describe the mechanism.

For a host with a dedicated NVIDIA GPU, first build this same image locally, then configure the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) and [Compose GPU reservation](https://docs.docker.com/compose/how-tos/gpu-support/) for the runtime container. NVIDIA documents `graphics` and `display` driver capabilities for OpenGL and X11, beyond the default compute and utility capabilities. An NVIDIA overlay is not shipped or validated here because neither the local machine nor the current CI runner provides a dedicated GPU. Validate renderer selection, Gazebo real-time factor, camera frames, and RViz on that hardware before treating it as a supported profile. The [performance guide](performance.md) gives the measurement commands and local baseline.
