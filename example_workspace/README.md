# Visit a landing pad

This is a separate ROS 2 workspace. With published images, first follow the README in the
extracted `platform` folder up to the block that copies this folder and pins it to the platform.
Then, in the copy, in Bash (define the function again in each new shell):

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

[AGENTS.md](AGENTS.md) is the short version of the rules, for people and coding agents.
[What to look for](#what-to-look-for) says how a good run ends. No ROS installation on the host is needed.

On GitHub, [the workflow](.github/workflows/checks.yaml) checks, builds, tests and flies this workspace on every
pull request. See "Checks on GitHub" in the platform's guide.

## Build and fly from a source checkout instead

For a local build, use a matching checkout on Linux x86-64 with Docker Engine 28+,
Docker Compose and Python 3.11+.

Start in the platform checkout, in Bash. If its local images are missing, first run
`tools/demo build` there. Build the platform once, then copy this directory out.

```bash
export PLATFORM="$PWD"
tools/demo dev-build --platform-dev
cp -R example_workspace ../pad-workspace
cd ../pad-workspace
```

From here on, stay in the copy. In each new shell set `PLATFORM` to the absolute path
of the platform checkout and define the function again.

```bash
pad_demo() { EDRA_PROJECT_ROOT="$PWD" "$PLATFORM/tools/demo" "$@"; }
pad_demo dev-build
pad_demo test
pad_demo up pad_visit --check --software
pad_demo up pad_visit --software --shadows off
pad_demo camera
pad_demo mission
pad_demo down
```

To fly the same mission with a downward fisheye camera, use
[`pad_visit_fisheye`](scenarios/pad_visit_fisheye.yaml) in both `up` commands.
Keep the stock resolution for the 130° diagonal view.

## What to look for

The check loads the mission, vehicle and simulator assets without starting a flight.
`pad_demo camera` prints for this drone (the counts differ from run to run):

```text
camera camera:
image=256 info=266 depth=0 depth_info=0 fps=20.0 errors=[]
camera front:
image=382 info=395 depth=0 depth_info=0 fps=30.0 errors=[]
```

`camera` is the downward camera and `front` the front one, by their names in the vehicle file.
`image` and `info` count the images and calibrations received, `depth` stays 0 without a depth
camera, and `fps` is images per simulated second. `errors=[]` also means that every message named
the frame `<name>_optical_frame`, although the line does not print it. Always run `pad_demo down`
after a session, even on failure.

After a good flight `mission` prints `status=4` and `landed and disarmed confirmed`: the drone
landed on the pad and came home. If it came home without a pad, the line says `last condition not
met: landed on a pad`. `pad_demo logs --no-follow core` prints what the programs said;
without `--no-follow` it goes on until Ctrl+C.

## Change the flight

- [The scenario](scenarios/pad_visit.yaml) uses the platform's `hidden_pad` arena,
  ArUco detector and target map. [VisitPad](src/pad_flight/trees/visit.xml) searches
  at 3 m, stops on a confirmed pad, lands there, takes off again and flies home.
  Without a pad it lands at home and reports the missed visit as a failure.
- The tree calls the platform's `ApproachTarget` from `reference_missions`.
  It follows the pad down on the same landing watch. The straight lens uses
  `land_height_m: 0.65`. The fisheye loses sight of the pad below about 0.8 m, so its
  scenario uses 0.9 m. The tree accepts heights from 0.6 to 1.25 m. A refusal on the
  way down makes the drone brake, climb and try once more before returning home.
- The mission's numbers, such as the search area and height, are in
  [visit.yaml](src/pad_flight/config/visit.yaml). A scenario can replace some of them:
  `mission: {name: visit, package: pad_flight, parameters: {takeoff_m: 2.5}}`.
- To try another vehicle, copy [the vehicle file](vehicles/x500_survey.yaml) to
  `vehicles/<name>.yaml`, change `name` to match and edit the mount. Keep the
  model name to reuse [the model](src/pad_sim/gz/models/x500_survey/model.sdf).
  For a new model, copy its directory under `src/pad_sim/gz/models/`, rename the
  model in both files and set `simulation: {model: {package: pad_sim, name: <new_model>}}`.
  `cameras:` and `simulation.cameras:` in the vehicle file choose which sensors are used. To build a drone
  without the front camera, include `model://x500` instead of `model://x500_mono_cam`, and
  take the wait for it out of `VisitPad`, which does not take off without that camera.
  Use names the platform does not already have. See `docs/vehicles.md` in the platform.
  Keep the stock resolution for the straight 130° diagonal view at 1280×960.

Run `pad_demo down` before rebuilding. Run `pad_demo dev-build` after changing C++ or adding package files. Changes in vehicle,
scenario and mission files need only `down` and `up`. Add `--vehicle <name>` to both `up` commands above.

## Add a ROS program of your own

[pad_watch](src/pad_watch/pad_watch/front_camera.py) is a small one: it says on
`front/working` whether the front camera delivers images, and writes it beside the drone in RViz
through `view/team`, which the platform's view shows (`docs/rviz.md` in the platform). To add another:

1. Put its package under `src/`, with `<edra_service>core</edra_service>` in `package.xml`.
2. List it in the scenario under `nodes: [...]` (with `camera: <name>` if it reads a camera). The short form
   `perception: {kind: aruco}` starts only the marker detector, so list `aruco_node` under `nodes:` as well, as `pad_visit.yaml`
   does. The programs start with the scenario, and again if they stop.
3. To let the mission use what it says, write a condition as in
   [conditions.cpp](src/pad_flight/src/conditions.cpp). A condition looks once. To wait for it,
   put it into `RetryUntilSuccessful` as `VisitPad` does before takeoff: with `Wait` on the
   ground, and with `Hold` in the air, so that the drone stays where it is.

### Example: count the images that show the marker

The marker detector publishes `vision_msgs/Detection3DArray` on `/perception/aruco/optical`, one
message for every image it looked at, also an empty one. It reports only the IDs in its settings
(`target_id: 7` in the scenario). The name of a marker is `results[].hypothesis.class_id`, such as
`DICT_4X4_50:7`. Save this as `src/pad_watch/pad_watch/marker_count.py`:

```python
"""Count the images that show marker 7."""

from rclpy.node import Node
from vision_msgs.msg import Detection3DArray

from node_tools.qos import OBSERVATIONS
from node_tools.runtime import run


class MarkerCount(Node):
    def __init__(self):
        super().__init__('marker_count')
        self.images = 0
        self.create_subscription(Detection3DArray, '/perception/aruco/optical', self.seen, OBSERVATIONS)

    def seen(self, message):
        classes = {result.hypothesis.class_id for found in message.detections for result in found.results}
        if 'DICT_4X4_50:7' in classes:
            self.images += 1
            self.get_logger().info(f'marker 7 in {self.images} images', throttle_duration_sec=2.0)


def main():
    run(MarkerCount)
```

`OBSERVATIONS` is the platform's setting for what detectors publish: reliable, the last 10 messages.
Then:

- in `src/pad_watch/setup.py`, add `'marker_count=pad_watch.marker_count:main'` to `console_scripts`;
- in `src/pad_watch/package.xml`, add `<exec_depend>vision_msgs</exec_depend>`;
- in `scenarios/pad_visit.yaml`, add under `nodes:`, beside `front_camera`:

```yaml
    - package: pad_watch
      executable: marker_count
```

Run `pad_demo check --fix`, which also wraps the line in `setup.py` that became too long. Then
run `pad_demo down`, `pad_demo dev-build`, `up` and `mission`, then read `pad_demo logs --no-follow core`.
The number is how many images showed the marker, not how many targets were confirmed: one pad gives
hundreds. For one entry per confirmed target, use the topic `targets` of the target map
(`docs/target-map.md` in the platform).
