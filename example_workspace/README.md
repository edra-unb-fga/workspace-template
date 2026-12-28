# Visit a landing pad

This is a separate ROS 2 workspace. With published images, follow the README
in the extracted platform directory. It defines `pad_demo` for the commands below.
For a local build, use a matching checkout on Linux x86-64 with Docker Engine 28+,
Docker Compose and Python 3.11+. No ROS installation on the host is needed.

## Build and fly from a source checkout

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

The check loads the mission, vehicle and simulator assets without starting a flight.
The camera probe should give `errors=[]` twice, for `camera_optical_frame` (down)
and `front_optical_frame`. Always run `pad_demo down` after a session, even on failure.

After a good flight `mission` prints `status=4` and `landed and disarmed confirmed`: the drone
landed on the pad and came home. If it came home without a pad, the line says `last condition not
met: landed on a pad`. `pad_demo logs --no-follow core` prints what the programs said;
without `--no-follow` it goes on until Ctrl+C.

## Change the flight

- [The scenario](scenarios/pad_visit.yaml) uses the platform's `hidden_pad` arena,
  ArUco detector and target map. [VisitPad](src/pad_flight/trees/visit.xml) searches
  at 3 m, stops on a confirmed pad, lands there, takes off again and flies home.
  Without a pad it lands at home and reports the missed visit as a failure.
- The `SurveyApproach` subtree takes its last look `last_look_m` above the pad (default 1.0 m).
  The tree checks before takeoff that the height is between 0.3 and 2.0 m inclusive.
  On flat ground use at least 0.6 m, because a lower look is refused in the air.
  It pauses at 1.2 m or the last look height, whichever is higher.
  [ApproachSlow](src/pad_flight/src/conditions.cpp) checks fresh odometry for
  a speed of at most 0.15 m/s before committing to the landing.
- The mission's numbers, such as the search area and height, are in
  [visit.yaml](src/pad_flight/config/visit.yaml). A scenario can replace some of them:
  `mission: {name: visit, package: pad_flight, parameters: {takeoff_m: 2.5}}`.
- To try another vehicle, copy [the vehicle file](vehicles/x500_survey.yaml) to
  `vehicles/<name>.yaml`, change `name` to match and edit the mount. Keep the
  model name to reuse [the model](src/pad_sim/gz/models/x500_survey/model.sdf).
  For a new model, copy its directory under `src/pad_sim/gz/models/`, rename the
  model in both files and set `model: {package: pad_sim, name: <new_model>}`.
  `cameras:` in the vehicle file only chooses which sensors are used. To build a drone
  without the front camera, include `model://x500` instead of `model://x500_mono_cam`, and
  take the wait for it out of `VisitPad`, which does not take off without that camera.
  Use names the platform does not already have. See `docs/vehicles.md` in the platform.
  Keep the stock resolution for the straight 130° diagonal view at 1280×960.

Run `pad_demo down` before rebuilding. Run `pad_demo dev-build` after changing C++ or adding package files. Changes in vehicle,
scenario and mission files need only `down` and `up`. Add `--vehicle <name>` to both `up` commands above.

## Add a ROS program of your own

[pad_watch](src/pad_watch/pad_watch/front_camera.py) is a small one: it says on
`front/working` whether the front camera delivers images. To add another:

1. Put its package under `src/`, with `<edra_service>core</edra_service>` in `package.xml`.
2. List it in the scenario under `perception: {kind: custom, nodes: [...]}`. The short form
   `kind: aruco` starts only the marker detector, so list that one as well, as `pad_visit.yaml`
   does. The programs start with the scenario, and again if they stop.
3. To let the mission use what it says, write a condition as in
   [conditions.cpp](src/pad_flight/src/conditions.cpp). A condition looks once. To wait for it,
   put it into `RetryUntilSuccessful` as `VisitPad` does before takeoff: with `Wait` on the
   ground, and with `Hold` in the air, so that the drone stays where it is.
