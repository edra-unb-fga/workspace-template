# Scenario contract

`scenarios/*.yaml` use schema version `1` and bind a stock PX4 Gazebo vehicle, world, expected camera kind and ROS topics, plus mission parameters. The Docker backed launcher validates the file and optional `--vehicle` and `--world` overrides before starting a simulator. Vehicle overrides must retain the same camera contract. Unknown names and invalid numeric mission values fail early.

`tools/demo up` and `tools/demo gui` also accept a runtime-only `--max-rtf` value from 0.25 to 1.0. The selected cap is recorded in `.runtime/scenario.json` and applied through Gazebo's physics service after startup; it does not alter the versioned YAML mission or asset contract. `--dri` is a runtime device option for hosts with `/dev/dri`. See [performance](performance.md) for the measured effect and timing limits.

| Scenario | PX4 model | Expected sensor |
| --- | --- | --- |
| `x500` | `gz_x500` | no camera |
| `x500_front` | `gz_x500_mono_cam` | forward RGB |
| `x500_down` | `gz_x500_mono_cam_down` | downward RGB |
| `x500_depth` | `gz_x500_depth` | forward RGB and depth |

The default `edra_marker` SDF is a clearly renamed, simplified derivative of the [PX4 ArUco world](https://github.com/PX4/PX4-gazebo-models/blob/main/worlds/aruco.sdf). The derivative retains the upstream BSD-3-Clause notice in `src/edra_sim/gz/worlds/LICENSE`. It includes a marker but no marker-guided control. Stock vehicles and marker assets come from the PX4 Gazebo asset submodule fixed by the PX4 release commit; project SDF files live under `src/edra_sim/gz/worlds` or `gz/models`.

Each camera scenario names its Gazebo RGB sensor and, for depth, the Gazebo depth topic. `tools/bridge.py` discovers the full model-scoped paths from `gz topic -l` after the selected vehicle spawns, then writes explicit `GZ_TO_ROS` mappings. This avoids assuming identical Gazebo topic paths across stock models. The stable ROS contract is `/camera/image_raw`, `/camera/camera_info`, and, for depth, `/camera/depth/image_raw`. Topic presence alone is insufficient; `edra_camera` verifies actual nonempty frames, calibration, frame IDs, and advancing timestamps. Scene content depends on pose and clipping; see the [camera guide](camera.md#what-should-be-visible).

Before adding a model or a world, document its source/license, sensor path, frame convention, and a variant test. Put independently released simulation libraries in a separate repository only when they really acquire their own consumers and lifecycle.
