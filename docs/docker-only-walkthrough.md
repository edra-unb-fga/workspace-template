# One mission with Docker, without Compose

The [regular walkthrough](walkthrough.md) uses Docker Compose. This path is for a Linux x86-64 X11 host with Docker Engine but no Compose plugin. It was tested on the EDRA desktop before Compose was installed there. All commands run from the repository root, the directory containing `docker/Dockerfile`. The long source build is needed only if `reference-starter:local` is absent or source files have changed; see [building and development](building.md).

## 1. Build and select the scenario

```bash
docker image inspect reference-starter:local >/dev/null 2>&1 || \
  docker build -f docker/Dockerfile -t reference-starter:local .
mkdir -p .runtime artifacts
docker run --rm --entrypoint bash reference-starter:local \
  /opt/reference/tools/inside.sh python3 /opt/reference/tools/scenario.py x500_down --max-rtf 1.0 > .runtime/scenario.json
# Front camera? Replace x500_down with x500_front in the scenario command.
# Depth camera? Replace x500_down with x500_depth.
# Base vehicle without a camera? Replace x500_down with x500.
# Different supported world? Add --world aruco after x500_down.
```

The generated `.runtime/scenario.json` is validated before the simulator starts. To change scenario or speed, stop the existing container, repeat the scenario command with your selection, and start a new container. `--max-rtf` accepts 0.25–1.0; omit it to request 1.0.

## 2. Open the GUI

This copyable command uses `/dev/dri` for Intel or modern AMD rendering, which was available and tested on the EDRA Intel desktop. Check the host and alternatives in [graphics setup](graphics.md) first. If that device is absent, diagnose the host before removing the device line for a software fallback. An authenticated X11 session needs a nonempty `DISPLAY` and an `xauth` entry.

```bash
touch .runtime/xauth
chmod 600 .runtime/xauth
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f .runtime/xauth nmerge -
docker run -d --name reference-gui --init --ipc=host \
  --device /dev/dri:/dev/dri \
  -e REFERENCE_HEADLESS=0 -e DISPLAY="$DISPLAY" \
  -e XAUTHORITY=/run/reference/xauth -e QT_X11_NO_MITSHM=1 -e ROS_DOMAIN_ID=0 \
  -v "$PWD/.runtime:/run/reference:ro" -v "$PWD/artifacts:/artifacts" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "$PWD/.runtime/xauth:/run/reference/xauth:ro" \
  reference-starter:local
```

For an NVIDIA host with its driver and [Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) configured, replace the `--device /dev/dri:/dev/dri` line with `--gpus all` and add `-e NVIDIA_DRIVER_CAPABILITIES=graphics,display,utility -e __GLX_VENDOR_LIBRARY_NAME=nvidia`. On a hybrid laptop where the iGPU drives X11, also add `-e __NV_PRIME_RENDER_OFFLOAD=1`. This NVIDIA route uses the same image but is not yet hardware-validated; the [Compose `--nvidia` profile](graphics.md#check-an-nvidia-host) is the documented main path.

Run `docker logs --tail 60 reference-gui` to inspect startup. Wait for `Ready for takeoff!`, then look for separate Gazebo Sim and RViz windows. The live image is in RViz's **Camera image** panel at the left; its center shows body/camera TF axes and, in an ArUco perception scenario, the target pose. The downward camera can show a uniform background while the vehicle is landed because its near clip intersects the ground. Look for the marker during takeoff.

## 3. Observe, fly, measure, and stop

Use another terminal at the repository root:

```bash
docker exec reference-gui bash /opt/reference/tools/inside.sh ros2 run camera_tools camera_probe --seconds 10
docker exec reference-gui bash /opt/reference/tools/inside.sh python3 /opt/reference/tools/run_mission.py
docker stats --no-stream reference-gui
docker exec reference-gui bash -lc 'timeout 4 gz topic -e -t /world/marker/stats' | grep real_time_factor
docker stop reference-gui
docker rm reference-gui
```

If you selected another world, replace `marker` in the stats topic with that world's name. The camera probe checks message contents and timestamps, while `mission status=4: landed and disarmed confirmed` confirms the explicit waypoint flight and landing. `docker logs -f reference-gui` follows logs live; Ctrl-C leaves the container running. A repeated run requires the earlier `reference-gui` container to be removed first. More inspection and rosbag commands are in the [regular walkthrough](walkthrough.md#4-inspect-ros-and-record-a-bounded-run).
