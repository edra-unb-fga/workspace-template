# Deployment boundaries

The supported simulation runtime runs two Docker containers (`sim` and `core`) on one Linux x86-64 host over an isolated Docker bridge network (`N2`). Gazebo, PX4 SITL, XRCE-DDS Agent, `ros_gz_bridge`, RViz, ROS nodes, and tests remain containerized. The host supplies Docker and the Compose plugin for the primary walkthrough, plus [graphics access](graphics.md) and X11 authentication for GUI mode. The [Docker-only path](docker-only-walkthrough.md) does not require Compose. No networked multi-computer deployment is in scope.

## Simulator/core boundary and N2 networking

[`compose.yaml`](../compose.yaml) defines two services sharing only an internal bridge network (`sim_bus`):

- **`sim_bus` (`N2` transport contract):** `driver: bridge`, `internal: true`, and `driver_opts.com.docker.network.bridge.gateway_mode_ipv4: isolated` (no external internet or host-gateway egress from the simulation bus).
- **Isolated IPC:** Both `sim` and `core` run with `ipc: private` (no shared `/dev/shm` between containers or host).
- **Deterministic DDS discovery:** Both `sim` and `core` set `ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, and `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`.
- **Health and lifecycle:** `sim` exposes a container healthcheck on `/tmp/reference-sim-ready` and cleans stale `/tmp/reference-*` scratch on startup; `core` depends on `sim` (`condition: service_healthy`) and can be restarted independently (`tools/demo restart-core`) without restarting Gazebo or PX4.
- **Graphics and evaluation boundaries:** Graphics overlays (`compose.gui.yaml`, `compose.dri.yaml`, `compose.nvidia.yaml`, `compose.software.yaml`) attach only to `sim`. `sim` owns all `ros_gz_bridge` instances (`/clock`, camera streams, and `/evaluation/vehicle_pose` when `evaluation.ground_truth` is true); `core` never imports `ros_gz_bridge` or invokes `gz`.

## Desktop clock and domain

The `sim` entrypoint starts and supervises the Gazebo `/clock` bridge for every scenario, including camera-free vehicles. It starts the camera bridge only when needed. The `core` launch file reads the resolved scenario from `/run/reference/scenario.json` and defaults to `use_sim_time:=true`. Setting `use_sim_time:=false` on `ros2 launch reference_missions demo.launch.py` selects system timestamps and steady elapsed time for the adapter without starting Gazebo. Keep simulation on the default clock. If the flight adapter, the mission runner or `camera_frames` exits, the application graph shuts down with an error exit code, in flight only [after the adapter has landed](mission-framework.md), unless the adapter itself exited; perception nodes restart after two seconds. Each container entrypoint supervises its own child processes.

Compose uses ROS domain 0 by default. To select a different domain, start with `ROS_DOMAIN_ID=42 tools/demo up x500_down`. The same value reaches both containers' ROS nodes and PX4's `UXRCE_DDS_DOM_ID` at startup. Reserve domains 171–180 for mock ROS tests. A different domain does not isolate Gazebo or PX4 ports on a single host, so `tools/demo` warns when another checkout runs. `tools/demo measure` needs the computer to itself, and legacy single-container simulations cannot run alongside the split stack.

## Shared multi-arch `core` image (`amd64` + `arm64`)

The `--target core` stage of [`docker/Dockerfile`](../docker/Dockerfile) builds the identical ROS 2 application workspace and matching `px4_msgs` on both `amd64` and native `arm64` runners, using distro `python3-numpy` (`2.3.5`) and [`docker/constraints.txt`](../docker/constraints.txt) without any PX4, Gazebo, RViz, or Agent packages. The `sim` image also builds on `arm64`, but only so that [CI can fly it](verification.md#flights-on-arm): it is not published, and it does not show that PX4 SITL or Gazebo run well on a Raspberry Pi, or anything about its camera or wiring. A real ARM64 companion deployment would connect `core` to a separate PX4 flight controller over a selected, tested XRCE-DDS transport, while a real camera publisher would publish calibrated `Image` and `CameraInfo` on the same ROS topics as simulation. Device access, libcamera stack, camera model, calibration, optical transform, and flight controller wiring need a hardware-specific experiment; no real-flight command should be inferred from simulation defaults.
