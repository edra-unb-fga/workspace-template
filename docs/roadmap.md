# Roadmap and implementation status

The [GitHub project](https://github.com/orgs/edra-unb-fga/projects/4) and its scoped issues track delivery. Version headings describe milestones, not published releases. The foundation implementation and current merge/check status are tracked in [PR #46](https://github.com/edra-unb-fga/workspace-template/pull/46). Local qualification does not imply a published release.

## Reference foundations (current work)

- Neutral package names, pinned Docker baseline, automatic Intel/AMD graphics selection and explicit mission execution.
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
| Same-machine two-container comparison | Reuse scenarios/interfaces; compare dependency isolation, reliability, camera/command latency, CPU/RAM and RTF before adopting the split |
| World-frame ArUco search and landing | Qualify time-aligned body/world fusion and bounded missing/stale-target behavior before sending observation-derived position goals |
| Ground-picture detection/landing geometry | Follow CPU detection qualification; require explicit scale/pose interpretation and ambiguity tests |
| PX4 precision landing comparison | Compare a supported [precision-landing pathway](https://docs.px4.io/main/en/advanced_features/precland) with ROS-generated position goals using a qualified fixture |
| Alternative PX4 adapter | Evaluate C++ examples and the [PX4 ROS 2 control interface](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface) behind the existing task boundary |
| Optical-flow positioning | Independently qualify PX4's stock flow model and estimator configuration; no companion-camera flow pipeline is implied |
| FOSS graphical BT viewer | Verify exact BT.CPP/Lyrical compatibility and adapt logs/topics without making flight depend on the GUI |
| Pi camera/flight controller | Choose concrete hardware/link, calibration and container devices; perform camera then flight validation separately |
| Optional inference backends | Compare CPU/GPU/runtime variants against the same freshness contract after measured CPU baseline |
| Separate SDK or world-assets repository | Demonstrate independent consumers/releases before introducing submodule and compatibility overhead |
| Agent skills | Add focused guidance only when recurring repository tasks justify it; AGENTS.md remains the entrypoint |

The current work publishes observations but does not fly from vision, bundle a tree GUI, distribute execution over multiple computers or create an external assets submodule. Those boundaries keep experiments independently testable.
