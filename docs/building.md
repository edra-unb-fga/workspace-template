# Build and develop locally

The split `core` (`reference-core:local`) and `sim` (`reference-sim:local`) images are built from a single multi-stage [`docker/Dockerfile`](../docker/Dockerfile) using the pinned ROS base, PX4 source, PX4 Gazebo assets, `px4_msgs`, and XRCE Agent. It does not require a prebuilt EDRA image from GHCR or host ROS/PX4 packages. Build from the repository root:

```bash
tools/demo build          # builds --target core (reference-core:local), then --target sim (reference-sim:local)
tools/demo build --core   # rebuilds only core
tools/demo build --sim    # rebuilds only sim
tools/demo build --no-cache   # recompiles everything; rarely needed
# With Buildx installed, show BuildKit progress (name both Compose files: compose.yaml alone builds nothing):
#   docker compose -f compose.yaml -f compose.build.yaml --progress plain build core sim
# Without Compose:
#   docker build --target core -f docker/Dockerfile -t reference-core:local .
#   docker build --target sim  -f docker/Dockerfile -t reference-sim:local .
```

The first `sim` build is large. Native source builds (`sim-px4` and `sim-agent`) cap build parallelism at `min(nproc, 4)` so 4-vCPU CI runners use all cores without OOM-thrashing high-core laptops. Because `core` stages and `sim` PX4/Agent stages are cleanly separated, editing application ROS packages (`src/px4_flight_adapter`, `src/mission_executor`, etc.), `tools/`, or `scenarios/` never rebuilds PX4 SITL or Micro XRCE-DDS Agent in `sim` (`sim-base`/`sim-px4`/`sim-agent` remain 100% cached). Inside `core`, builds are further split into `px4_msgs`, `BehaviorTree.ROS2`/deps, `pip`/BT-check, C++ (`flight_interfaces`, `mission_executor`, `downstream_example`), Python/resource (`px4_flight_adapter`, `reference_missions`, `camera_tools`, `aruco_perception`), and selective runtime copies. Documentation and Compose files are excluded from the image context (except `docs/dependencies.md`), so editing those alone does not invalidate any Docker layer. Adding a new ROS package under `src/` requires declaring `<export><edra_service>` (`core`, `sim`, or `core-vision`) in its `package.xml` (discovered by `tools/packages.py` and checked by `EDRA012`), documenting it in the [module map](architecture.md#package--service-module-map) (`EDRA014`), and adding its `COPY` and `--packages-select` entries to the corresponding stage of `docker/Dockerfile` (checked by `tests/repo/test_dockerfile.py`).

In GitHub Actions CI, `build-core` and `build-sim` run in parallel as the single-writer `mode=min` GHA cache producers for `core-amd64` and `sim-amd64` (also gating core isolation and unit tests in Stage 1), while parallel Stage 2 test jobs (`desktop-core`, `desktop-missions`, `desktop-aruco`) get the finished images of their own run. After its tests pass, each build job uploads its image as an artifact of the run (`image-core`, `image-sim`: `docker save`, compressed with zstd, kept for one day); the test jobs load both and verify that their canonical fingerprints match `build-core` and `build-sim`. A run on `main` can replace cache entries that a pull request is about to read, so the cache only makes builds faster and never decides what the test jobs use. No registry login or secret is involved, so this also works for pull requests from forks. After the day is over, use **Re-run all jobs** instead of **Re-run failed jobs**, because the images are gone. [matrix.yaml](../.github/workflows/matrix.yaml) and [release.yaml](../.github/workflows/release.yaml) read the caches but hand no image to another job: each image is built and tested in the same job. The release builds once more to push; `verify-registry` then stops the release if the pushed image is not the tested one. The `arm64` job is the sole cache writer for `core-arm64`; it builds and loads `--target core` natively on ARM64 and runs the core isolation check and `pytest -m core`, which includes `test_mission_executor`. Workflows default to GitHub-hosted runners via fork-safe Actions variables (`CI_DESKTOP_RUNNER`, defaulting to `ubuntu-24.04`; `CI_ARM64_RUNNER`, defaulting to `ubuntu-24.04-arm`), so forks run out of the box while organizations with compatible Ubuntu 24.04 runners that have `zstd` (for example, Blacksmith) can opt in via repository or organization Actions variables without modifying workflow YAML.

For the current development loop:

```bash
tools/demo down
tools/demo build
tools/demo up x500_down --dri
# Try a different scenario by replacing x500_down with x500_front, x500_depth, or x500.
# Try a different supported world by adding --world aruco.
tools/demo check            # runs offline static checks (use --fix to apply Ruff/clang-format fixes)
tools/demo test             # runs -m core in core, -m sim in sim, and -m repo against checkout
tools/demo test --platform-only  # runs only tests/platform/ (shared downstream contracts)
tools/demo verify
tools/demo down
```

Use `gui` instead of `up` to inspect Gazebo/RViz. Graphics selection is automatic unless overridden; see [graphics](graphics.md). For clean-image execution, source edits require rebuilding the affected target (`--core` or `--sim`) and restarting. For development, use the source overlay below. Avoid editing generated `.runtime/scenario.json`; select a versioned scenario and restart instead. Retain the [dependency pins](dependencies.md) and image digests.

## Which code runs

| Command | Runs | Stops, naming the files, when |
| --- | --- | --- |
| `tools/demo test` | the built images | an image holds other source, scenarios, profiles, vehicles, tools or tests than the checkout |
| `tools/demo test --dev`, `up --dev`, `gui --dev` | this checkout over the built images | a `dev-build` is older than the checkout, or the image differs in something the overlay does not replace (Docker dependency inputs, `core-vision` packages) |
| `tools/demo up`, `gui` without `--dev` | the built images | an image cannot be read; one that merely differs from the checkout starts with a warning |

The message names the fix: `tools/demo build --core|--sim` or `tools/demo dev-build --core|--sim`. The comparison takes about a second, reads file contents (so a dirty checkout is fine) and never builds anything. It covers the files that `docker/Dockerfile` copies into the images, not the Dockerfile's own instructions: rebuild after editing those. Nor are changes to file permissions alone, a deleted `docker/Dockerfile`, or `REFERENCE_SCENARIO_PATH` and `REFERENCE_CORE_OVERLAYS` when you point them into the image yourself. Launchers of published images (`EDRA_PLATFORM_JSON`) are not compared with a checkout.

## Graphics hardware

The image build is the same for Intel, AMD, and NVIDIA hosts. Gazebo and RViz choose hardware at **run time**. The [graphics guide](graphics.md) is the source of truth for host drivers, `/dev/dri`, NVIDIA Container Toolkit, runtime flags, and validation. The [performance guide](performance.md) records the tested Intel baseline.

## Incremental source development

To skip mechanical formatting commits in `git blame`, run
`git config blame.ignoreRevsFile .git-blame-ignore-revs` once in this checkout.

After a clean `tools/demo build`, build the mounted overlays separately (`install-core` for `core`, `install-sim` for `sim`):

```bash
tools/demo dev-build
# Or rebuild only one service:
# tools/demo dev-build --sim
tools/demo up x500_down --dev
# For graphical inspection: tools/demo gui x500_down --dev
tools/demo test --dev
tools/demo verify
tools/demo down
```

The test tree is split by ownership under `tests/`: `tests/platform/` (reusable platform contracts, auto-marked `platform`), `tests/reference/` (named template scenarios, markers, and ArUco examples, auto-marked `reference`), and `tests/repo/` (Docker, CI, lint, and CLI checks, marked `repo`). Shared pytest hooks and `repo_root()` live in `tools/edra_pytest.py` (loaded by `tests/conftest.py`). Use `tools/demo test --platform-only` to run only `tests/platform/` via explicit directory selection.

`--dev` runs the whole checkout: packages from the overlay, and `tools/`, `scenarios/`, `profiles/`, `vehicles/` and the container entrypoint scripts straight from the mounted files (`--platform-dev` is the same option under its older name). The development overlay mounts this checkout at `/workspace`; `build-core`/`install-core`/`log-core` and `build-sim`/`install-sim`/`log-sim` are persistent, ignored directories owned by your host UID so `core` and `sim` package graphs never cross-contaminate. No host ROS installation is used. Source edits are visible to the containers; a `dev-build` rebuild is needed for compiled code and installed resources, and running processes must be restarted to load changes. `dev-build` refuses to rebuild under a simulation started with `--dev`:
`land` it, run `tools/demo down`, rebuild and start again. Edits that need no rebuild load with
`tools/demo up <scenario> --dev --restart`, which replaces the running simulation. Keep clean-image verification as the final gate: a successful overlay build is not release evidence.

Python, XML and YAML edits are linked in a qualified `--symlink-install` build; restart
processes to load them. Rebuild after changing compiled code, interfaces, entrypoints,
dependencies or resource installation, and after adding, renaming or deleting a file in a
package. `--dev` compares against what the last full `dev-build` of each service was built
from. A `dev-build` with package filters (`--packages-select`, ...) clears that record, so
run a plain `tools/demo dev-build` before the next `--dev` command; it is incremental. After
other colcon options (`--cmake-args`, ...) it has to be `tools/demo dev-build --clean`,
because CMake remembers them. Run a plain `dev-build` once after `down` if the overlay
predates this record.
The colcon-compatible setuptools pin is necessary: newer setuptools changed editable
installation behavior and left stale copied Python code during qualification.

## A separate workspace on a local build

Run `tools/demo dev-build --platform-dev` in the platform checkout after building its images.
From a separate workspace with its own `src/`, `scenarios/` and `vehicles/`, set `PLATFORM`
to the absolute path of that checkout. In Bash:

```bash
project_demo() { EDRA_PROJECT_ROOT="$PWD" "$PLATFORM/tools/demo" "$@"; }
project_demo dev-build
project_demo up my_scenario --check --software
project_demo up my_scenario --software
project_demo mission
project_demo down
```

Replace `my_scenario` with the scenario name. The check runs both preflight phases,
including the installed mission and simulator model, and exits before starting the simulator.
Use the same function for every command so that logs, artifacts and cleanup belong to this
workspace. With `EDRA_PROJECT_ROOT` alone, the platform development build is mounted read-only
at `/workspace` and the project's packages build and run at `/project`. No release manifest is
needed. Each package declares its service in `package.xml`. Pick distinct package, vehicle,
scenario and arena names. The platform's packages and scenarios remain available.

After a platform rebuild, run `project_demo dev-build` again if the platform build record
changed. This rebuilds project packages against the current headers and messages.
If the project has a `tests/` directory, `project_demo test` runs those tests with both
builds mounted, whether or not a simulation is running. Unmarked tests run in core.

## Existing release image

The [released-baseline guide](released-baseline.md) pins the existing v0.1.3 GHCR digest and its matching source checkout. It is an older baseline; use the local build above for the current code. A new release image is recorded only after its own verification.
