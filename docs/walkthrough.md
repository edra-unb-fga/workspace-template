# One mission with Docker Compose

Run host commands from the repository root, the directory containing `compose.yaml` and `tools/demo`. This is the supported path for a Linux x86-64 X11 desktop. Docker, the [Docker Compose plugin](https://docs.docker.com/compose/install/linux/), and `xauth` must be available on the host; ROS, PX4, and Gazebo stay inside the image. Check [graphics setup](graphics.md) to choose an Intel/AMD, NVIDIA, or software runtime. For a host without Compose, use the separate [Docker-only walkthrough](docker-only-walkthrough.md).

## 1. Build the image locally

```bash
docker version
docker compose version
printf 'DISPLAY=%s\n' "$DISPLAY"     # must be nonempty for GUI mode
xauth list "$DISPLAY"               # must show an X11 cookie
ls /dev/dri/renderD*                  # required for the Intel/AMD --dri example below
tools/demo build
```

The first build compiles PX4 and takes substantial time and disk space. Later builds reuse Docker's cached PX4, agent, and message layers when their inputs have not changed. See [building and development](building.md) for cache behavior, a full rebuild, and the edit/rebuild loop. The image is built from source locally; a registry image is not required.

## 2. Start the simulator

```bash
tools/demo gui x500_down --dri --max-rtf 0.5
# No /dev/dri? Diagnose the host with docs/graphics.md before using a software fallback.
# Modern AMD integrated/discrete GPU? Use the same --dri command.
# NVIDIA GPU? Replace --dri with --nvidia after its host toolkit setup (unverified here).
# Front camera instead? tools/demo gui x500_front --dri --max-rtf 0.5
# Depth camera instead? tools/demo gui x500_depth --dri --max-rtf 0.5
# Base x500, without a camera? tools/demo gui x500 --dri --max-rtf 0.5
# PX4's ArUco world instead? tools/demo gui x500_down --world aruco --dri --max-rtf 0.5
tools/demo logs
```

`gui` validates the selected [scenario](scenarios.md), opens Gazebo and RViz, and leaves the drone on the ground. The mission is never automatic. Press Ctrl-C to stop following logs without stopping the container. Wait for PX4's `Ready for takeoff!` message and the Gazebo vehicle. The selected world and stock model are visible in Gazebo's Entity Tree.

`--dri` exposes a host Intel/AMD `/dev/dri` render device. It raised this host's measured Gazebo speed substantially; the [graphics guide](graphics.md) explains host driver checks, the same AMD path, the NVIDIA profile, and fallback behavior. `--max-rtf 0.5` asks Gazebo to advance simulation at no more than approximately half wall-clock speed while keeping its 4 ms physics step. The achieved rate can be lower when hardware is overloaded; the option does not guarantee a smooth GUI. The supported range is 0.25–1.0. See [performance and speed control](performance.md). GPU selection and the speed cap also work with `tools/demo up` for a headless run.

## 3. Check the camera and fly

In another terminal opened at the same repository root:

```bash
tools/demo camera                    # checks actual Image and CameraInfo messages
tools/demo mission                   # arm, take off, go to one waypoint, hold, land
tools/demo measure                   # save one CPU, memory, and Gazebo-stat snapshot
```

The camera probe checks transport, calibration, frame ID, and advancing timestamps; it does not prove that the scene has visual detail. In RViz, look at the **Camera image** panel on the left. The large gray center is RViz's unused 3D view. With `x500_down`, the marker and ground become visible during takeoff; when landed, the stock camera can be too close to the ground for its 0.1 m near clip and show a uniform background. `mission` prints `mission status: SUCCESS` after landing. A mission slowed by the speed cap takes longer in wall time, and flight actions still have bounded wall-clock deadlines from the scenario.

For a repeatable headless flight and camera check instead of the GUI session:

```bash
tools/demo down
tools/demo up x500_down --dri
# Choose a different stock sensor contract by changing x500_down to x500_front or x500_depth.
# Choose another supported world by adding --world aruco.
tools/demo verify
tools/demo down
```

## 4. Inspect ROS and record a bounded run

With a container running, `tools/demo shell` opens a ROS-configured shell. Inside it:

```bash
gz topic -l
ros2 node list
ros2 action list -t
ros2 topic echo --once /clock
ros2 param get /flight_adapter use_sim_time
ros2 topic echo --once /fmu/out/vehicle_status_v1
ros2 topic hz /camera/image_raw   # Ctrl-C after observing a rate
```

The base `x500` scenario has no camera, while `x500_depth` adds `/camera/depth/image_raw`. See the [camera contract](camera.md) for frame and topic details. To save a rosbag, start this command inside `tools/demo shell`, then run `tools/demo mission` in another host terminal before the timeout:

```bash
timeout 120 ros2 bag record -o /artifacts/waypoint \
  /fmu/out/vehicle_status_v1 /fmu/out/vehicle_local_position_v1 \
  /camera/image_raw /camera/camera_info
```

The bag appears in host `artifacts/`. Choose a fresh output name for each run. End the GUI session with `tools/demo down`. For mission-tree state and optional visualization tools, see [Behavior Tree observability](behavior-tree-observability.md).
