# Roadmap and implementation status

The [GitHub project](https://github.com/orgs/edra-unb-fga/projects/4) and its scoped issues track delivery. Version headings describe milestones, not published releases. On merged `main` (`8eeca7afcc599cc41848593202cff70edeecc724`), reference foundations ([PR #46](https://github.com/edra-unb-fga/workspace-template/pull/46)), the Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty / PX4 `v1.18.0` migration ([PR #52](https://github.com/edra-unb-fga/workspace-template/pull/52)), and the split `core` + `sim` N2 container architecture ([PR #56](https://github.com/edra-unb-fga/workspace-template/pull/56) / [issue #24](https://github.com/edra-unb-fga/workspace-template/issues/24)) are complete. Local and CI qualification does not imply a published release.

## Reference foundations (current work)

- Neutral package names, pinned Docker baseline, automatic Intel/AMD graphics selection and explicit mission execution.
- Split multi-arch `core` (`amd64` + `arm64`) and x86-64 `sim` N2 container architecture ([PR #56](https://github.com/edra-unb-fga/workspace-template/pull/56) / [issue #24](https://github.com/edra-unb-fga/workspace-template/issues/24), benchmarked in [performance](performance.md#interleaved-monolith-bf4d445-vs-split-n2-ec63762-headless-benchmark)) with fork-safe CI runner override variables (`CI_DESKTOP_RUNNER`, `CI_ARM64_RUNNER`).
- Official BehaviorTree.ROS2 executor/plugins, selectable waypoint/route/hover missions, execution contexts, confirmed safe cancellation/recovery and land/rearm regression.
- Source-mounted incremental colcon workflow and downstream mission/plugin example.
- Canonical camera optical frames/calibration and ArUco optical/body observations with evaluation-only truth comparison (domain-specific 2-class landing-pad detection via LiteRT/NCNN tracked in [issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31)).
- Forkable template architecture and upstream compatibility conventions tracked under [Epic #1](https://github.com/edra-unb-fga/workspace-template/issues/1).
- Deterministic benchmark yard, repeatable measurements and measured graphics profiles.
- Compose-first walkthrough, Docker-only alternative, focused architecture/development/perception/diagnostic guides, issue/project workflow.

Current evidence and remaining gates belong in [verification](verification.md). Native ARM64 qualification means the ROS companion builds; it does not establish Pi camera or real-flight operation.

## Later experiments

| Experiment | Boundary and prerequisite |
|---|---|
| Forkable template extension seams & ergonomics | Define clean mission/perception extension seams, guardrails, and upstream-compatibility conventions ([issue #47](https://github.com/edra-unb-fga/workspace-template/issues/47)) |
| 2-class landing-pad world & LiteRT/NCNN detector | Add blue/yellow landing-pad fixture, optional vision layer, and manifest contract ([issue #31](https://github.com/edra-unb-fga/workspace-template/issues/31)) |
| Tested release image consumption | Publish and verify fresh GHCR digest pull workflow alongside source builds ([issue #11](https://github.com/edra-unb-fga/workspace-template/issues/11)) |
| Native PX4/ROS 2 Zenoh transport evaluation | Compare `rmw_zenoh_cpp` against the FastDDS baseline for single-drone sim and companion deployments ([issue #54](https://github.com/edra-unb-fga/workspace-template/issues/54)) |
| World-frame ArUco search and landing | Qualify time-aligned body/world fusion and bounded missing/stale-target behavior before sending observation-derived position goals |
| Ground-picture detection/landing geometry | Follow CPU detection qualification; require explicit scale/pose interpretation and ambiguity tests |
| PX4 precision landing comparison | Compare a supported [precision-landing pathway](https://docs.px4.io/main/en/advanced_features/precland) with ROS-generated position goals using a qualified fixture |
| Alternative PX4 adapter | Evaluate C++ examples and the [PX4 ROS 2 control interface](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface) behind the existing task boundary |
| Optical-flow positioning | Independently qualify PX4's stock flow model and estimator configuration; no companion-camera flow pipeline is implied |
| FOSS graphical BT viewer | Verify exact BT.CPP/Lyrical compatibility and adapt logs/topics without making flight depend on the GUI |
| Pi camera/flight controller | Choose concrete hardware/link, calibration and container devices; perform camera then flight validation separately ([issue #25](https://github.com/edra-unb-fga/workspace-template/issues/25)) |
| Optional inference backends | Compare CPU/GPU/runtime variants against the same freshness contract after measured CPU baseline |
| Separate SDK or world-assets repository | Demonstrate independent consumers/releases before introducing submodule and compatibility overhead |
| Agent skills | Add focused guidance only when recurring repository tasks justify it; AGENTS.md remains the entrypoint |

The current work publishes observations but does not fly from vision, bundle a tree GUI, distribute execution over multiple computers or create an external assets submodule. Those boundaries keep experiments independently testable.
