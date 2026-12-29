# One mission with Docker, without Compose

The [regular walkthrough](walkthrough.md) uses Docker Compose. This path is for a Linux x86-64 X11 host with Docker Engine but no Compose plugin. All commands run from the repository root, the directory containing `docker/Dockerfile`. The long `sim` build is needed only if `reference-sim:local` is absent or simulator inputs change; see [building and development](building.md).

## 1. Build both images and select the scenario

```bash
docker image inspect reference-core:local >/dev/null 2>&1 || \
  docker build --target core -f docker/Dockerfile -t reference-core:local .
docker image inspect reference-sim:local >/dev/null 2>&1 || \
  docker build --target sim -f docker/Dockerfile -t reference-sim:local .
mkdir -p .runtime artifacts
docker run --rm --entrypoint bash reference-core:local \
  /opt/reference/tools/inside.sh python3 /opt/reference/tools/scenario.py x500_down --max-rtf 1.0 > .runtime/scenario.json
# Only the simulator's image holds the models. This adds what it reads from them, such as where the camera sits.
docker run --rm -v "$PWD/.runtime:/run/reference:ro" --entrypoint bash reference-sim:local \
  /opt/reference/tools/inside.sh python3 /opt/reference/tools/prepare_sim.py --check /run/reference/scenario.json \
  > .runtime/checked && sed -n 's/^edra-record: //p' .runtime/checked > .runtime/scenario.json
# Front camera? Replace x500_down with x500_front in the scenario command.
# Depth camera? Replace x500_down with x500_depth.
# Base vehicle without a camera? Replace x500_down with x500.
# Different supported world? Add --world aruco after x500_down.
```

The generated `.runtime/scenario.json` is validated before the containers start. To change scenario or speed, stop both containers, repeat both commands with your selection, and start fresh containers. `--max-rtf` accepts 0.25 to 5.0 and defaults to 1.0. The simulator can run more slowly than requested.

## 2. Create the isolated `N2` network and open the GUI

This copyable command uses `/dev/dri` for Intel or modern AMD rendering, which was available and tested on the EDRA Intel desktop. Check the host and alternatives in [graphics setup](graphics.md) first. An authenticated X11 session needs a nonempty `DISPLAY` and an `xauth` entry.

```bash
if docker network inspect reference-sim-bus >/dev/null 2>&1; then
  net_ok=$(docker network inspect --format '{{.Driver}}|{{.Internal}}|{{index .Options "com.docker.network.bridge.gateway_mode_ipv4"}}' reference-sim-bus)
  test "$net_ok" = 'bridge|true|isolated' || { echo "Existing reference-sim-bus is not an isolated N2 bridge ($net_ok)" >&2; exit 2; }
else
  docker network create --driver bridge --internal \
    -o com.docker.network.bridge.gateway_mode_ipv4=isolated reference-sim-bus
fi

touch .runtime/xauth
chmod 600 .runtime/xauth
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f .runtime/xauth nmerge -

docker run -d --name reference-sim --init --ipc=private --network reference-sim-bus \
  --label reference.stack=edra-reference \
  --device /dev/dri:/dev/dri \
  -e REFERENCE_HEADLESS=0 -e DISPLAY="$DISPLAY" \
  -e XAUTHORITY=/run/reference/xauth -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID=0 \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  -v "$PWD/.runtime:/run/reference:ro" -v "$PWD/artifacts:/artifacts" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "$PWD/.runtime/xauth:/run/reference/xauth:ro" \
  reference-sim:local

# Wait up to 180s for sim to become healthy (/tmp/reference-sim-ready), failing early if it exits:
ready=0
for _ in $(seq 1 90); do
  if docker exec reference-sim test -f /tmp/reference-sim-ready 2>/dev/null; then
    ready=1
    break
  fi
  if [[ "$(docker inspect --format '{{.State.Running}}' reference-sim 2>/dev/null)" != true ]]; then
    echo 'reference-sim exited during startup:' >&2
    docker logs --tail 60 reference-sim >&2 || true
    exit 1
  fi
  sleep 2
done
if (( ! ready )); then
  echo 'Timed out waiting for reference-sim readiness:' >&2
  docker logs --tail 60 reference-sim >&2 || true
  exit 1
fi

docker run -d --name reference-core --init --ipc=private --network reference-sim-bus \
  --label reference.stack=edra-reference \
  -e ROS_DOMAIN_ID=0 -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  -v "$PWD/.runtime:/run/reference:ro" -v "$PWD/artifacts:/artifacts" \
  reference-core:local
```

For an NVIDIA host with its driver and [Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) configured, replace the `--device /dev/dri:/dev/dri` line on `reference-sim` with `--gpus all` and add `-e NVIDIA_DRIVER_CAPABILITIES=graphics,display,utility -e __GLX_VENDOR_LIBRARY_NAME=nvidia`. On a hybrid laptop where the iGPU drives X11, also add `-e __NV_PRIME_RENDER_OFFLOAD=1`. This NVIDIA route is not yet hardware-validated; the [Compose `--nvidia` profile](graphics.md#check-an-nvidia-host) is the documented main path.

Run `docker logs --tail 60 reference-sim` and `docker logs --tail 60 reference-core` to inspect startup. Wait for `Ready for takeoff!`, then look for separate Gazebo Sim and RViz windows. The live image is in RViz's **Camera image** panel at the left; its center shows body/camera TF axes and, in an ArUco perception scenario, the target pose.

## 3. Observe, fly, measure, and stop

Use another terminal at the repository root:

```bash
docker exec reference-core bash /opt/reference/tools/inside.sh ros2 run camera_tools camera_probe --seconds 10
docker exec reference-core bash /opt/reference/tools/inside.sh python3 /opt/reference/tools/run_mission.py
docker stats --no-stream reference-sim reference-core
docker exec reference-sim bash -lc 'timeout 4 gz topic -e -t /world/marker/stats' | grep real_time_factor
docker stop reference-core reference-sim
docker rm reference-core reference-sim
docker network rm reference-sim-bus
```

If you selected another world, replace `marker` in the stats topic with that world's name. The camera probe checks message contents and timestamps inside `reference-core`, while `mission status=4: run-<uuid> landed and disarmed confirmed` confirms the explicit waypoint flight and landing. Ctrl-C on that `docker exec` command does not stop the drone. Run it again with `--cancel` from another terminal to land. More inspection and rosbag commands are in the [regular walkthrough](walkthrough.md#4-inspect-ros-and-record-a-bounded-run).
