# One mission with Docker Compose

From build to cleanup, on a Linux x86-64 desktop with X11. All commands run on the host from the repository root. You need Docker Engine 28 or newer, the [Docker Compose plugin](https://docs.docker.com/compose/install/linux/), Python 3.11 or newer and `xauth`. ROS, PX4 and Gazebo stay inside the containers. Without Compose, use the [Docker-only walkthrough](docker-only-walkthrough.md).

## 1. Build the images

```bash
docker version
docker compose version
printf 'DISPLAY=%s\n' "$DISPLAY"     # must not be empty for the GUI
xauth list "$DISPLAY"               # must show an X11 cookie
ls /dev/dri/renderD*                # optional: Intel/AMD graphics, selected automatically
tools/demo build
```

The first build compiles PX4 and takes long. Later builds reuse what has not changed. [Building](building.md) covers caching, rebuilding and editing code. Nothing is downloaded from a registry of this project; the [released image](released-baseline.md) is older and optional.

## 2. Start the simulator

```bash
tools/demo gui x500_down
tools/demo logs                     # Ctrl-C stops following, not the simulator
```

`gui` checks the [scenario](scenarios.md), starts both containers, and opens Gazebo and RViz. The drone stays on the ground until you start a mission. Wait for `Ready for takeoff!` in the logs and for the drone in Gazebo.

| To change | Add |
| --- | --- |
| Drone | Use `x500_front`, `x500_depth` or `x500` (no camera) instead of `x500_down` |
| World | `--world aruco` or `--world benchmark_yard` |
| Mission | `--mission route` or `--mission hover` |
| Graphics | `--software` to use no graphics card, `--dri` to insist on Intel/AMD, `--nvidia` after [its setup](graphics.md#check-an-nvidia-host) (never tried on hardware) |
| Image quality | `--profile fast` for smaller images and no shadows; see [performance](performance.md) |
| Speed | `--max-rtf 5` requests five times real speed (0.25 to 5, default 1). See the speed reached with `tools/demo measure` |

The same options work with `up`, which starts without windows. [What was checked](verification.md#walkthrough-on-two-containers-2026-12-24-issue-104) of this page on the current system, and what was not, is recorded separately. If a container has stopped right after startup, both commands say so: read `tools/demo logs`, fix the cause and retry with `--restart`. `tools/demo help` lists all commands.

## 3. Check the camera and fly

In another terminal opened at the same repository root:

```bash
tools/demo camera                    # checks actual Image and CameraInfo messages
tools/demo mission                   # arm, take off, go to one waypoint, hold, land
tools/demo measure                   # save one snapshot of processor, memory and simulation speed
```

The camera probe checks transport, calibration, frame ID, and advancing timestamps; it does not prove that the scene has visual detail. In RViz, look at the **Camera image** panel on the left. The center is the body-frame 3D view: TF axes are shown there, and an ArUco scenario adds a green pose marker. The default flight scenario has no perception node, so no green marker is expected. With `x500_down`, the marker and ground become visible during takeoff; when landed, the stock camera can be too close to the ground for its 0.1 m near clip and show a uniform background. `mission` prints `mission status=4: run-<uuid> landed and disarmed confirmed` after success, `mission status=5: run-<uuid> mission cancelled; ...` when cancelled, and `Mission failed (run-<uuid>): <reason>` with the cause when a mission fails. A mission slowed by the speed cap takes longer in wall time.

To stop your own mission, press Ctrl-C in its terminal or send SIGTERM to the `tools/demo mission` process. The same works for `tools/demo verify`. Before dispatch, this prevents the flight. During a mission it cancels the whole tree, including any remaining flights. Wait for the final message. The launcher exits with 130 for Ctrl-C or 143 for SIGTERM. A second Ctrl-C keeps waiting. A script's background job (`tools/demo mission &`) ignores Ctrl-C, as shells arrange for every background job: stop it with SIGTERM. Closing the terminal also stops the mission. When you save the output, use `| tee -i mission.log`, because Ctrl-C ends plain `tee` and hides the final message. If landing is unconfirmed, check `/flight/state` before doing anything else. Use `tools/demo mission --cancel` from another terminal only when you intend to cancel whichever mission is active.

The same flight and camera check without windows:

```bash
tools/demo down
tools/demo up x500_down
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
ros2 param get /flight_node use_sim_time
ros2 topic echo --once /fmu/out/vehicle_status_v4
ros2 topic hz /camera/image_raw   # Ctrl-C after observing a rate
```

The base `x500` scenario has no camera, while `x500_depth` adds `/camera/depth/image_raw`. See the [camera contract](camera.md) for frame and topic details. To save a rosbag, start this command inside `tools/demo shell`, then run `tools/demo mission` in another host terminal before the timeout:

```bash
timeout --signal=INT 120 ros2 bag record -o /artifacts/waypoint --topics \
  /fmu/out/vehicle_status_v4 /fmu/out/vehicle_local_position_v1 \
  /clock /mission/state /mission/transitions /flight/state \
  /camera/image_raw /camera/camera_info
```

SIGINT lets rosbag finalize; `timeout` normally returns 124 at its deadline. Inspect the resulting bag with `ros2 bag info`. With images at stock resolution, 70 seconds took 4.3 GiB; the Behavior Tree guide has a state-only example. The bag appears in host `artifacts/`. Choose a fresh output name for each run. End the GUI session with `tools/demo down`. For mission-tree state and optional visualization tools, see [Behavior Tree observability](behavior-tree-observability.md).

## 5. Repeat, change, and develop

After confirmed landing, `tools/demo mission` runs another execution in the same simulation. Each captures a fresh estimated local origin. To change the scenario, use `tools/demo gui x500_front --restart` (or `up` for headless). Restart first cancels a running tree, saves container logs, and resets PX4/Gazebo. It does not continue an old flight context. Another checkout can run its own simulator at the same time on its own isolated network (with a warning that both share this computer; image tags are shared). `benchmark` and `measure` refuse while another checkout runs containers, and starting another simulator during `measure` spoils it (so `measure` checks again after sampling). A simulator refuses to start beside a running benchmark or beside simulators started by an old version of this platform (one container). Two limits: stop the simulator before you move or rename its folder, or the next `up` starts a second one; and do not start another simulator between two runs of a benchmark, or its next run is refused and it writes no summary.

Use [incremental container development](building.md#incremental-source-development) for Python/C++/resource edits and [mission composition](mission-framework.md) for selectable trees and the downstream plugin example. Run a clean image build and the applicable [verification gates](verification.md) before treating an overlay result as qualified. For marker poses, see the [camera page](camera.md); for measurements, [performance](performance.md); for all other scenarios, the [list of examples](gui-audit.md).
