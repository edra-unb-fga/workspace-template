# Visit a landing pad

This is a separate ROS 2 workspace. It needs a local checkout of the EDRA platform at
the same revision, on Linux x86-64 with Docker Engine 28+, Docker Compose and Python 3.11+.
No ROS installation on the host is needed.

## Build and fly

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
pad_demo up pad_visit --check --software
pad_demo up pad_visit --software --shadows off
pad_demo camera
pad_demo mission
pad_demo down
```

The check loads the mission, vehicle and simulator assets without starting a flight.
The camera probe should give `errors=[]` twice, for `camera_optical_frame` (down)
and `front_optical_frame`. Always run `pad_demo down` after a session, even on failure.

## Change the flight

- [The scenario](scenarios/pad_visit.yaml) uses the platform's `hidden_pad` arena,
  ArUco detector and target map. [VisitPad](src/pad_flight/trees/visit.xml) searches
  at 3 m, stops on a confirmed pad, lands there, takes off again and flies home.
  Without a pad it lands at home and reports the missed visit as a failure.
- The `SurveyApproach` subtree takes its last look 1 m above the pad.
  [ApproachSlow](src/pad_flight/src/approach_speed.cpp) checks fresh odometry for
  a speed of at most 0.15 m/s before committing to the landing.
- To try another vehicle, copy [the vehicle file](vehicles/x500_survey.yaml) to
  `vehicles/<name>.yaml`, change `name` to match and edit the mount. Keep the
  model name to reuse [the model](src/pad_sim/gz/models/x500_survey/model.sdf).
  For a new model, copy its directory under `src/pad_sim/gz/models/`, rename the
  model in both files and set `model: {package: pad_sim, name: <new_model>}`.
  Use names the platform does not already have. See `docs/vehicles.md` in the platform.
  Keep the stock resolution for the straight 130° diagonal view at 1280×960.

Run `pad_demo dev-build` after changing C++ or adding package files. Vehicle YAML
changes need only a restart. Add `--vehicle <name>` to both `up` commands above.
