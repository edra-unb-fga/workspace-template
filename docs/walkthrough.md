# One mission with Docker Compose

Run host commands from the repository root, the directory containing `compose.yaml` and `tools/demo`. This is the supported path for a Linux x86-64 X11 desktop. Docker, the [Docker Compose plugin](https://docs.docker.com/compose/install/linux/), and `xauth` must be available on the host; ROS, PX4, and Gazebo stay inside the image. Check [graphics setup](graphics.md) to choose an Intel/AMD, NVIDIA, or software runtime. For a host without Compose, use the separate [Docker-only walkthrough](docker-only-walkthrough.md).

## 1. Build the image locally

```bash
docker version
docker compose version
printf 'DISPLAY=%s\n' "$DISPLAY"     # must be nonempty for GUI mode
xauth list "$DISPLAY"               # must show an X11 cookie
ls /dev/dri/renderD*                  # optional check; accessible Intel/AMD devices are selected automatically
tools/demo build
```

The first build compiles PX4 and takes substantial time and disk space. Later builds reuse Docker's cached PX4, agent, and message layers when their inputs have not changed. See [building and development](building.md) for cache behavior, a full rebuild, and the edit/rebuild loop. The image is built from source locally; a registry image is not required. The [existing released baseline](released-baseline.md) is an optional older snapshot with its own matching checkout.

## 2. Start the simulator

```bash
tools/demo gui x500_down
# Drone: replace x500_down with x500_front, x500_depth, or x500 (no camera).
# World: append --world aruco or --world benchmark_yard.
# Mission: append --mission route or --mission hover.
# Speed: append --max-rtf 0.5 if 1x cannot be sustained.
# Graphics: Intel/AMD DRI is automatic; force --software to disable GPU access.
# NVIDIA: append --nvidia after the host toolkit setup (hardware unverified).
# Faster graphics: append --profile fast; see docs/performance.md for tradeoffs.
tools/demo logs
```

`gui` validates the selected [scenario](scenarios.md), opens Gazebo and RViz, and leaves the drone on the ground. The mission is never automatic. Press Ctrl-C to stop following logs without stopping the container. Wait for PX4's `Ready for takeoff!` message and the Gazebo vehicle. The selected world and stock model are visible in Gazebo's Entity Tree.

Both `up` and `gui` check that `sim` and `core` are still running after startup. If either has exited, inspect `tools/demo logs` and retry with `--restart` after fixing the cause. The startup check only establishes that the containers are running. The mission client waits for flight readiness separately. Use `tools/demo help` to list commands. An unknown command exits with status 2.

The default uses an accessible host Intel/AMD render device, otherwise warns and selects software. `--dri` requires device access; `--software` disables it. It raised this host's measured Gazebo speed substantially; the [graphics guide](graphics.md) explains host driver checks, the same AMD path, the NVIDIA profile, and fallback behavior. `--max-rtf 0.5` asks Gazebo to advance simulation at no more than approximately half wall-clock speed while keeping its 4 ms physics step. The achieved rate can be lower when hardware is overloaded; the option does not guarantee a smooth GUI. The supported range is 0.25–1.0. See [performance and speed control](performance.md). GPU selection and the speed cap also work with `tools/demo up` for a headless run.

## 3. Check the camera and fly

In another terminal opened at the same repository root:

```bash
tools/demo camera                    # checks actual Image and CameraInfo messages
tools/demo mission                   # arm, take off, go to one waypoint, hold, land
tools/demo measure                   # save one CPU, memory, and Gazebo-stat snapshot
```

The camera probe checks transport, calibration, frame ID, and advancing timestamps; it does not prove that the scene has visual detail. In RViz, look at the **Camera image** panel on the left. The center is the body-frame 3D view: TF axes are shown there, and an ArUco scenario adds a green pose marker. The default flight scenario has no perception node, so no green marker is expected. With `x500_down`, the marker and ground become visible during takeoff; when landed, the stock camera can be too close to the ground for its 0.1 m near clip and show a uniform background. `mission` prints `mission status=4: landed and disarmed confirmed` after success. Status 5 means cancelled; its detail still states whether recovery confirmed landing. A mission slowed by the speed cap takes longer in wall time, and flight actions still have bounded wall-clock deadlines from the scenario.

To stop your own mission, press Ctrl-C in its terminal or send SIGTERM to the `tools/demo mission` process. The same works for `tools/demo verify`. Before dispatch, this prevents the flight. During a mission it cancels the whole tree, including any remaining flights. Wait for the final message. The launcher exits with 130 for Ctrl-C or 143 for SIGTERM. A second Ctrl-C keeps waiting. A script's background job (`tools/demo mission &`) ignores Ctrl-C, as shells arrange for every background job: stop it with SIGTERM. Closing the terminal also stops the mission. When you save the output, use `| tee -i mission.log`, because Ctrl-C ends plain `tee` and hides the final message. If landing is unconfirmed, check `/flight/state` before doing anything else. Use `tools/demo mission --cancel` from another terminal only when you intend to cancel whichever mission is active.

For a repeatable headless flight and camera check instead of the GUI session:

```bash
tools/demo down
tools/demo up x500_down
# Choose a different stock sensor contract by changing x500_down to x500_front or x500_depth.
# Choose another supported world by adding --world aruco.
tools/demo verify
tools/demo down
```

## 4. Inspect ROS and record a bounded run

With the split containers running, `tools/demo shell` opens a ROS-configured shell inside `core` (use `tools/demo shell sim` for Gazebo commands inside `sim`):

```bash
# In tools/demo shell sim:
gz topic -l

# In tools/demo shell (core):
ros2 node list
ros2 action list -t
ros2 topic echo --once /clock
ros2 param get /flight_adapter use_sim_time
ros2 topic echo --once /fmu/out/vehicle_status_v4
ros2 topic hz /camera/image_raw   # Ctrl-C after observing a rate
```

The base `x500` scenario has no camera, while `x500_depth` adds `/camera/depth/image_raw`. See the [camera contract](camera.md) for frame and topic details. To save a rosbag, start this command inside `tools/demo shell`, then run `tools/demo mission` in another host terminal before the timeout:

```bash
timeout --signal=INT 120 ros2 bag record -o /artifacts/waypoint \
  /fmu/out/vehicle_status_v4 /fmu/out/vehicle_local_position_v1 \
  /clock /mission/state /mission/transitions /flight/state \
  /camera/image_raw /camera/camera_info
```

SIGINT lets rosbag finalize; `timeout` normally returns 124 at its deadline. Inspect the resulting bag with `ros2 bag info`. Image recording can consume much more disk than the state-only example in the Behavior Tree guide. The bag appears in host `artifacts/`. Choose a fresh output name for each run. End the GUI session with `tools/demo down`. For mission-tree state and optional visualization tools, see [Behavior Tree observability](behavior-tree-observability.md).

## 5. Repeat, change, and develop

After confirmed landing, `tools/demo mission` runs another execution in the same simulation. Each captures a fresh estimated local origin. To change the scenario, use `tools/demo gui x500_front --restart` (or `up` for headless). Restart first cancels a running tree, saves container logs, and resets PX4/Gazebo. It does not continue an old flight context. Another checkout cannot start a competing reference simulator.

Use [incremental container development](building.md#incremental-source-development) for Python/C++/resource edits and [mission composition](mission-framework.md) for selectable trees and the downstream plugin example. Run a clean image build and the applicable [verification gates](verification.md) before treating an overlay result as qualified. For calibrated fiducial observations or optional CPU detection, follow [camera/perception](camera.md). For repeatable load measurements, follow [performance](performance.md).


For a scenario-by-scenario GUI review, including all mission and perception examples, see [replay the graphical examples](gui-audit.md).
