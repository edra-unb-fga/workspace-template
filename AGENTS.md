# Agent entrypoints

## Purpose

Two-container PX4–ROS 2 starter: `sim` (`reference-sim:local`, `amd64`; built for `arm64` only to test) runs PX4 SITL, Gazebo Jetty, XRCE Agent, `ros_gz_bridge`, and RViz2; `core` (`reference-core:local`, `amd64`/`arm64`) runs the ROS 2 Lyrical application graph, flight adapter, BT executor, and perception. `scenarios/*.yaml` and `vehicles/*.yaml` are the source of truth for assets and missions.

## Read first

- [README.md](README.md) — quick start and package overview.
- [docs/architecture.md](docs/architecture.md) — container split and Package & Service Module Map.
- [docs/linting.md](docs/linting.md) — active static checks (`EDRA000`–`EDRA015`) and exemptions.
- Topic guides in `docs/` (`control-boundary.md`, `camera.md`, `scenarios.md`, `building.md`, `verification.md`) and [.github/WORKFLOW.md](.github/WORKFLOW.md).

## Commands

- `tools/demo check` / `tools/demo check --fix` — offline static checks (Ruff, clang-format, ShellCheck, actionlint, `edra_lint`).
- `tools/demo test [--all|-m core|-m sim|-m repo] [--platform-only] [--dev]` — unit and contract tests.
- `tools/demo dev-build [--core|--sim]` / `tools/demo build [--core|--sim]` — source overlays or clean images.
- `tools/demo up x500_down [--dev]`, `tools/demo verify`, `tools/demo down` — headless flight/camera check and cleanup.
- `test` and `up --dev` stop when an image or `dev-build` is older than the checkout; `up` without `--dev` warns and runs the image as built.

## Definition of done

- `tools/demo check` passes (`0 findings, 1 exemption`) and `git diff --check` is clean.
- Affected unit tests pass (including `--platform-only` when touching shared platform contracts) and default headless `up` + `verify` + `down` passes for runtime changes.
- Run the four-scenario matrix for model/camera changes and `tools/demo failsafe` for Offboard ownership changes.
- Record image digest/ID and remaining unverified paths in the PR.

## Never

- Do not import `px4_msgs` or publish `/fmu/in/*` outside `src/px4_flight_adapter` (`EDRA001`).
- Do not reference `/evaluation` inside `src/` (`EDRA002`).
- Do not use raw `yaml.load`/`safe_load` or `os.system` (`TID251`); use `tools/yamlio.py` and `subprocess.run`.
- Do not block ROS callbacks/ticks with sleeps or spins (`EDRA004`), hardcode camera topics (`EDRA005`), or leave EDRA containers running.
