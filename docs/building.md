# Build and develop locally

The desktop image is built from the pinned ROS base, PX4 source, PX4 Gazebo assets, `px4_msgs`, and XRCE Agent in [`docker/Dockerfile`](../docker/Dockerfile). It does not require a prebuilt EDRA image from GHCR or host ROS/PX4 packages. Build from the repository root:

```bash
tools/demo build
# With Buildx installed, show BuildKit progress: docker compose --progress plain build reference
# Without Compose: docker build -f docker/Dockerfile -t reference-starter:local .
```

The first build is large. Docker's [layer cache](https://docs.docker.com/build/cache/) is the progressive build mechanism currently supported: the expensive pinned PX4, Agent, and `px4_msgs` stages precede `COPY . /opt/reference/`. Editing project source invalidates the final copy and colcon layer, while unchanged earlier layers remain cached. `.dockerignore` excludes documentation and Compose files from the image build context, so editing those alone does not rebuild colcon. This is a cached **image rebuild**, not a live bind-mounted colcon workspace or a separate image for each ROS package. The local test host has Compose but lacks Buildx: `tools/demo build` warns and successfully falls back to Docker's classic builder, reusing its cached PX4 layers. Other hosts may use BuildKit with `--progress plain`. [Docker's build documentation](https://docs.docker.com/reference/cli/docker/compose/build/) explains Compose rebuild options.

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

The image build is the same for Intel, AMD, and NVIDIA hosts. Gazebo and RViz choose hardware at **run time**. The [graphics guide](graphics.md) is the source of truth for host drivers, `/dev/dri`, NVIDIA Container Toolkit, runtime flags, and validation. The [performance guide](performance.md) records the tested Intel baseline.

## Incremental source development

After a clean `tools/demo build`, build the mounted application workspace:

```bash
tools/demo dev-build
# Subsequent changes: restrict the rebuild to the affected package and prerequisites.
# tools/demo dev-build --packages-up-to px4_flight_adapter
tools/demo up x500_down --dev
# For graphical inspection: tools/demo gui x500_down --dev
tools/demo test
tools/demo verify
tools/demo down
```

The development overlay mounts this checkout at `/workspace`; `build`, `install`, and
`log` are persistent, ignored directories owned by your host UID. No host ROS installation
is used. Source edits are visible to the container; a colcon rebuild is needed for compiled
code and installed resources, and running application processes must be restarted to load
changes. Use `--restart` for a full simulation reset after rebuilding. Keep clean-image
verification as the final gate: a successful overlay build is not release evidence.
