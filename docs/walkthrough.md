# Run and inspect one mission

Run all host commands from the repository root, the directory containing `compose.yaml` and `tools/demo`. Open a second terminal in the same directory for inspection and the explicit mission. The default scenario, `x500_down`, loads the project `edra_marker` world and a downward monocular camera. Starting the simulator does **not** start the mission.

## Before starting

On a Linux x86-64 X11 desktop, confirm that Docker can reach its daemon, Docker Compose is available, and your graphical session has an X11 authentication cookie:

```bash
docker version
docker compose version
printf 'DISPLAY=%s\n' "$DISPLAY"
xauth list "$DISPLAY"
```

`DISPLAY` and the `xauth` listing should be nonempty. The first image build compiles PX4 and needs substantial disk space, RAM, and time. ROS, PX4, and Gazebo are installed in the image, not on the host. If this host lacks the Compose plugin, use the [Docker-only commands below](#docker-only-gui-on-a-host-without-compose).

## Open Gazebo and RViz with Compose

In the first terminal:

```bash
tools/demo build
tools/demo gui x500_down
tools/demo logs
```

`tools/demo gui` validates the scenario, prepares a scoped X11 cookie, and starts the single container. `tools/demo logs` follows startup; press Ctrl-C to stop following logs without stopping the container. Wait for Gazebo's world and vehicle to load and PX4's `Ready for takeoff!` message. Gazebo Sim and RViz should open as separate windows. If a window is missing, see [troubleshooting](troubleshooting.md#gui-and-x11).

In the second terminal, check actual ROS camera messages and then request the flight:

```bash
tools/demo camera
tools/demo mission
```

The camera command reports image and camera-info counts and exits nonzero for missing, empty, stale, or incorrectly framed data. The mission waits for the action servers, arms, takes off, travels to the scenario's local ENU waypoint, holds, and lands. Success prints `mission status: SUCCESS`. The tree is the high-level caller; PX4 retains stabilization and its configured failsafes. End the session with `tools/demo down` from either terminal.

## Docker-only GUI on a host without Compose

The local test host has Docker but no Compose plugin. The following is the equivalent sequence tested there with the prebuilt `edra-reference:local` image. Run it from the repository root in an authenticated X11 session. If the image is absent, build it first with `docker build -f docker/Dockerfile -t edra-reference:local .`; this is the same large source build as `tools/demo build`.

```bash
mkdir -p .runtime artifacts
docker run --rm --entrypoint python3 edra-reference:local \
  /opt/edra/tools/scenario.py x500_down > .runtime/scenario.json
touch .runtime/xauth
chmod 600 .runtime/xauth
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f .runtime/xauth nmerge -
docker run -d --name edra-gui --init --ipc=host \
  -e EDRA_HEADLESS=0 -e DISPLAY="$DISPLAY" \
  -e XAUTHORITY=/run/edra/xauth -e QT_X11_NO_MITSHM=1 -e ROS_DOMAIN_ID=0 \
  -v "$PWD/.runtime:/run/edra:ro" -v "$PWD/artifacts:/artifacts" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "$PWD/.runtime/xauth:/run/edra/xauth:ro" \
  edra-reference:local
```

The commands below work in another host terminal after startup. They use the same container and scenario as the Compose example:

```bash
docker logs --tail 60 edra-gui
docker exec edra-gui bash /opt/edra/tools/inside.sh ros2 run edra_camera camera_probe --seconds 10
docker exec edra-gui bash /opt/edra/tools/inside.sh python3 /opt/edra/tools/run_mission.py
docker stop edra-gui
docker rm edra-gui
```

To follow startup live instead, run `docker logs -f edra-gui` in another terminal; Ctrl-C only stops following logs. Do not mix `tools/demo down` with this manual container: stop it by name as shown. A repeated run needs the earlier `edra-gui` container removed first.

## Inspect the graph and record a mission

With the Compose container running, `tools/demo shell` opens a shell with the ROS environment. With the Docker-only container, use `docker exec -it edra-gui bash /opt/edra/tools/inside.sh bash`. Inside either shell, inspect:

```bash
gz topic -l
ros2 node list
ros2 action list -t
ros2 topic echo --once /clock
ros2 param get /flight_adapter use_sim_time
ros2 topic echo --once /fmu/out/vehicle_status_v1
ros2 topic hz /camera/image_raw           # Ctrl-C after observing a rate
```

The `x500` base scenario has no camera, and `x500_depth` also provides `/camera/depth/image_raw`. The stable camera topic and frame contract is described in the [camera guide](camera.md). Use `tools/demo verify` after `tools/demo up x500_down` for the bounded headless world, flight, landing, and camera check; it also checks more than topic presence.

To save a bounded rosbag2 recording with Compose, start the command below inside `tools/demo shell`, then run `tools/demo mission` in another host terminal before the timeout:

```bash
timeout 120 ros2 bag record -o /artifacts/waypoint \
  /fmu/out/vehicle_status_v1 /fmu/out/vehicle_local_position_v1 \
  /camera/image_raw /camera/camera_info
```

The bag appears under the host `artifacts/` directory. Choose a fresh output name for each recording. PlotJuggler is useful for comparing timed signals, diagnostics when adding health aggregation, QGroundControl for PX4 parameters or mode state, and Groot2 when the tree grows enough to warrant live BT inspection. These are optional follow-ups to the first demonstration.
