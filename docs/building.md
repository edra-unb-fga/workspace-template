# Build and develop locally

The desktop image is built from the pinned ROS base, PX4 source, PX4 Gazebo assets, `px4_msgs`, and XRCE Agent in [`docker/Dockerfile`](../docker/Dockerfile). It does not require a prebuilt EDRA image from GHCR or host ROS/PX4 packages. Build from the repository root:

```bash
tools/demo build
# With Buildx installed, show BuildKit progress: docker compose --progress plain build reference
# Without Compose: docker build -f docker/Dockerfile -t reference-starter:local .
```

The first build is large. Native source builds (PX4 SITL, Micro XRCE-DDS Agent, and OpenCV 5)
cap build parallelism at `min(nproc, 4)` so 4-vCPU CI runners use all cores without
OOM-thrashing high-core laptops. Docker's [layer cache](https://docs.docker.com/build/cache/)
preserves the costly pinned PX4, Agent, `px4_msgs`, OpenCV, and BT layers before the application
layers. Application builds are split into separate `pip`/BT-check, C++ (`flight_interfaces`,
`mission_executor`, `downstream_example`), Python/resource/sim/bringup, and final repository
context layers, so Python, tool, or scenario edits reuse the cached `px4_msgs`, `pip`, and C++
layers. Documentation and Compose files are excluded from the image context, so editing those
alone does not invalidate any Docker layer. Adding a new ROS package under `src/` requires
adding its `COPY` and `--packages-select` entries to `docker/Dockerfile` (and
`docker/Dockerfile.arm64` when companion-eligible), which `tests/test_ci_docker.py` verifies.
For faster source iteration use the mounted workspace below. The test host lacks Buildx;
Compose warns and successfully uses the classic builder. Other hosts can use BuildKit's
`--progress plain`. See [Compose build options](https://docs.docker.com/reference/cli/docker/compose/build/).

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

Use `gui` instead of `up` to inspect Gazebo/RViz. Graphics selection is automatic unless
overridden; see [graphics](graphics.md). For clean-image execution, source edits require
an image rebuild and restart. For development, use the source overlay below. Avoid editing
generated `.runtime/scenario.json`; select a versioned scenario and restart instead.
`docker compose build --no-cache reference` deliberately recompiles the entire baseline
and is usually unnecessary. Retain the [dependency pins](dependencies.md) and image identity.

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

Python edits are linked in a qualified `--symlink-install` build; restart processes to
load them. Rebuild after changing entrypoints, dependencies or resource installation.
The colcon-compatible setuptools pin is necessary: newer setuptools changed editable
installation behavior and left stale copied Python code during qualification.

## Existing release image

The [released-baseline guide](released-baseline.md) pins the existing v0.1.3 GHCR digest and its matching source checkout. It is an older baseline; use the local build above for this implementation branch. A new release image is recorded only after its own verification.
