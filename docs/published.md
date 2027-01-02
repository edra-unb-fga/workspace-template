# Fly the example with published images

Use Linux x86-64, Docker Engine 28 or newer with the Compose plugin, Bash, `flock` (part of util-linux, on nearly every Linux) and Python 3.11+.
Windows and macOS are not supported. AMD and NVIDIA graphics are experimental: see [which computers work](https://github.com/edra-unb-fga/workspace-template/blob/main/docs/graphics.md#which-computers-work).
You need no Git checkout, ROS installation or registry login. Start in an empty directory.
Use the tag of a successful release in place of the example version below.

## Get the platform once

Run each block in the same Bash shell. Stop if any command fails. The platform is a
file bundle. Create a stopped container to copy it out, using the digest Docker reports.
The block stops when `platform` exists already, so that two versions never mix.

```bash
version=v0.3.0
(
set -eo pipefail
if [ -e platform ]; then echo 'The folder platform exists already. See "Upgrade" in the guide.' >&2; exit 1; fi
repo=ghcr.io/edra-unb-fga/workspace-template
docker compose version
docker pull "$repo/platform:$version" | tee pull.log
ref="$repo/platform@$(awk '/^Digest:/ {print $2}' pull.log)"
cid=$(docker create "$ref" unused)
trap 'docker rm "$cid"' EXIT
docker cp "$cid:/platform" ./platform
printf '%s\n' "$ref" > platform/.image-ref
python3 -c 'import json, subprocess
for image in json.load(open("platform/platform.json"))["images"].values():
    subprocess.run(["docker", "pull", image["ref"]], check=True)'
)
```

This pulls core, sim and tools at the exact digests in the bundle. Keep the extracted
directory intact. If the block stops halfway, remove the new `platform` folder and run it again.

Copy the example and pin that copy to the same platform. Do this only once: the copy is
your workspace.

```bash
if [ -e pad-workspace ]; then
  echo 'pad-workspace exists already. It is your workspace: keep it.' >&2
  false
else
  cp -R platform/example_workspace pad-workspace &&
    cp platform/.image-ref pad-workspace/.edra-platform &&
    cd pad-workspace
fi
```

## Build, test and fly

Run these commands from the copy. In a new shell, return to that directory and
define the function again. The launcher mounts your workspace automatically.

```bash
pad_demo() { ../platform/launcher/edra "$@"; }
pad_demo dev-build
pad_demo test
pad_demo up pad_visit --check --software
pad_demo up pad_visit --software --shadows off
pad_demo camera
pad_demo mission
pad_demo down
```

The first `up` checks the mission, scenario and simulator assets without starting a flight.
It checks [fixed takeoff heights](mission-framework.md#what-is-checked-before-takeoff).
The flight node still checks points and speeds in flight. [Flight behaviour](flight-behaviour.md) lists what is refused.
Run `pad_demo check` to check the files in your workspace with the platform's tools.
It works offline. Use `pad_demo check --fix` to apply automatic Python and C/C++
fixes and review the edits. Its last line is `check: passed` or `check: failed (...)`. The checks skip the platform's detector pattern
(EDRA003), documentation map (EDRA014) and Git blame history. See
`docs/linting.md` in the platform for the rules. Put your tests in `tests/`.
Unmarked tests run in core. A project with only core tests can show “no tests ran”
in the simulator after the core results. Use `pad_demo test -m core` to run only core.

Nothing runs `colcon test`, so `pad_demo test` does not run your packages' own tests: to run
them by hand, start the simulator with `up`, open `pad_demo shell core` and type:

```bash
colcon --log-base log-core test --base-paths src --build-base build-core \
  --install-base install-core --python-testing pytest --packages-select pad_watch
colcon test-result --test-result-base build-core --verbose
```

Look for two camera results with `errors=[]` and a mission result of `status=4`
with landing and disarming confirmed. In another shell use `pad_demo land` to land now.
Always run `pad_demo down` after the flight, including after errors, and before rebuilding.
The README in the copy explains the pad visit and how to edit it.

Keep `.edra-platform` with your project. A different platform digest stops startup.

## Checks on GitHub

The example brings [a workflow](../example_workspace/.github/workflows/checks.yaml) for GitHub Actions.
Put your workspace in a repository of its own, with `.edra-platform`, and push:

```bash
git init -b main && git add -A && git commit -m 'Start the workspace'
git remote add origin https://github.com/<you>/<repository>.git
git push -u origin main
```

It runs on pull requests and on pushes to `main`. It downloads the platform that `.edra-platform`
pins, checks your files, installs what `package.xml` names, builds, runs `tests/` and flies `pad_visit`
with software rendering. Expect 10 to 15 minutes. In a private repository they count against the free
minutes of your GitHub plan. To fly another scenario, change `SCENARIO` in the file.
A run that failed keeps its logs under "Artifacts".

A workspace without the file gets it from a newer platform. Upgrade first, then, in the workspace:

```bash
mkdir -p .github/workflows && cp ../platform/example_workspace/.github/workflows/checks.yaml .github/workflows/
```

Found a bug in the platform? [Bring the repair back](repairs.md).

## Save a camera picture

While the simulator runs, open `pad_demo shell core` and enter this line:

```bash
python3 -c 'import cv2, rclpy; from cv_bridge import CvBridge; from rclpy.wait_for_message import wait_for_message; from sensor_msgs.msg import Image; from rclpy.qos import qos_profile_sensor_data as qos; rclpy.init(); ok, image = wait_for_message(Image, rclpy.create_node("save_picture"), "/camera/image_raw", qos_profile=qos, time_to_wait=30); print(ok and cv2.imwrite("/artifacts/camera.png", CvBridge().imgmsg_to_cv2(image, "bgr8")))'
```

`True` means that `artifacts/camera.png` in your workspace has the picture. For the front camera of
`pad_visit`, read `/front/image_raw` instead. On the ground the downward camera can show only one colour.

## Add a package that needs a system library

A ROS package names what it needs in its `package.xml`, by
[rosdep](https://docs.ros.org/en/lyrical/Tutorials/Intermediate/Rosdep.html) name. To let `pad_watch`
read a serial port, add `<exec_depend>python3-serial</exec_depend>` to `src/pad_watch/package.xml`.
Then, in your copy with `pad_demo` defined as above, run this and fly:

```bash
pad_demo down && pad_demo deps && pad_demo dev-build --clean
```

`deps` asks `rosdep` in the platform images which apt packages are missing and adds them to a
local image for each service that needs one. It needs internet access and sends the build only
those names, never your files. Run it again after copying the project, changing dependencies or
upgrading the platform. If you forget, `up` says so.

Write ROS packages by their ROS name, such as `demo_nodes_cpp`, and leave out `ament_python`,
which is not a rosdep name. There is no support for pip packages or vendor drivers. ROS and
platform libraries are never upgraded, so a package that needs newer ones does not install.

## Upgrade to a new version

Finish the flight first. The old version's images stay on disk unless you remove them, which only works before `platform`
is gone: after `pad_demo down`, remove any `edra-workspace-*` images that `deps` made, then run
`python3 -c 'import json; print(*[i["ref"] for i in json.load(open("../platform/platform.json"))["images"].values()])' | xargs docker image rm`.

Then, in your workspace, with `pad_demo` defined as above:

```bash
pad_demo down && cd .. && rm -rf platform
```

The folder is removed only if `down` succeeded. `platform` holds only files from the image. Your work is in `pad-workspace`, which stays.
Now run the first block under "Get the platform once" again, with the new tag in its
`version=` line. Do not copy the example again. Then pin your workspace to the new
platform and rebuild:

```bash
cp platform/.image-ref pad-workspace/.edra-platform &&
  cd pad-workspace &&
  pad_demo deps &&
  pad_demo dev-build --clean
```

`pad_demo` works as before, because the new launcher is in the same place.

### From v0.2 to v0.3.0

Upgrade as above. Missions keep working, and old vehicle and scenario files are still read: `up` says which
file is old and what to write instead. Messages only gained fields, but the rebuild is needed.

Change these by hand if your workspace uses them:

| You have | What happens | Do this |
| --- | --- | --- |
| `rviz_config: {package: reference_bringup, name: camera}` in a scenario | That view is gone | Delete the line: the [new view](rviz.md) shows the mission, the pads and the camera |
| A program or RViz view of your own that reads `/perception/aruco/markers` | The topic is gone | Read `/perception/aruco/body`, in the same frame `base_link`. Its type is `vision_msgs/Detection3DArray` |
| A detector made from `DetectorNode` with a `show()` function | `show()` is never called, and nothing warns you | Delete it. RViz can draw detections directly: add your topic to [a view of your own](rviz.md), or publish other drawings on `view/team` |
| A vehicle without GPS and without the line `localization: vision`, such as one with PX4's `x500_flow` | The start waits for GPS, then stops | Only `gps` and `sim_truth`, the simulator's exact position, can be [checked](vehicles.md) so far. Stay on v0.2 with such a vehicle |
| A launch file of your own that reads `/run/reference/scenario.json` | Fields have moved | Read `nodes` instead of `perception.nodes`, `vehicle.position.sources` instead of `vehicle.localization`, and `vehicle.simulation` for the model and its sensors |

To write a file in the new form, set `schema: 3` in a [scenario](scenarios.md) or `schema: 2` in a
[vehicle](vehicles.md). One file cannot mix both forms.

A trial version such as v0.3.0-rc1 can still change. The rules for v0.3.x will be added here when v0.3.0 is out.
